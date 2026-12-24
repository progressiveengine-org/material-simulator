// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/drivesim_transit_stop_3d_solver.h"
#include "physics/vv_benchmark_suite.h"
#if MS_HAS_PROGRESSIVE_ENGINE
#include "render/pe_scene_bridge.h"
#endif

#include <cassert>
#include <cstdio>

int main() {
  std::printf("=== DriveSim Procedural Transit Stop Full-Assembly Destruction Tests ===\n");

  // 1. All 4 Procedural Stop Variants + Deformable SHS Column Mesh Check
  {
    const ms::TransitStopVariant vars[] = {
        ms::TransitStopVariant::CompactBusShelter26m,
        ms::TransitStopVariant::StandardBusShelter38m,
        ms::TransitStopVariant::TramHubShelter46m,
        ms::TransitStopVariant::SimplePoleBenchStop,
    };
    for (const auto v : vars) {
      ms::DriveSimTransitStopConfig c{};
      c.variant = v;
      c.impact_speed_kmh = 58.0;
      c.angle_mode = ms::StopImpactAngleMode::ObliqueCorner35Deg;
      ms::DriveSimTransitStop3DSolver sol(c);
      ms::DriveSimTransitStopSummary s{};
      for (int k = 0; k < 55; ++k) s = sol.step(0.025);
      assert(s.kerb_climbed);
      assert(s.buckled_columns >= 1);
      assert(!sol.statusJson().empty());
      const auto col_mesh = sol.buildDeformedColumnMesh(0, 18, 12);
      assert(col_mesh.positions.size() == 18u * 12u * 3u);
      assert(!col_mesh.indices.empty());
      if (v != ms::TransitStopVariant::SimplePoleBenchStop) {
        const auto gm = sol.buildOpticalStopGlassMesh();
        assert(!gm.positions.empty() && gm.normals.size() == gm.positions.size() && !gm.indices.empty());
        const auto rfm = sol.buildDeformedRoofFrameMesh();
        assert(!rfm.positions.empty() && rfm.colors.size() == rfm.positions.size() && !rfm.indices.empty());
        const auto rgm = sol.buildDeformedRoofGlassMesh();
        assert(!rgm.positions.empty() && rgm.normals.size() == rgm.positions.size() && !rgm.indices.empty());
      }
    }
    std::printf("[STOP-1] All 4 DriveSim Procedural Stop Variants + Live Deformable SHS Columns OK\n");
  }

  // 2. Speed Regime Progression for 1.5t Passat into Standard 3.8m Bus Shelter
  {
    auto runSpeed = [](double kmh) {
      ms::DriveSimTransitStopConfig c{};
      c.variant = ms::TransitStopVariant::StandardBusShelter38m;
      c.angle_mode = ms::StopImpactAngleMode::HeadOnFrontBay;
      c.vehicle = ms::StopVehiclePreset::Passat3bg1500kg;
      c.impact_speed_kmh = kmh;
      ms::DriveSimTransitStop3DSolver sol(c);
      ms::DriveSimTransitStopSummary s{};
      for (int k = 0; k < 60; ++k) s = sol.step(0.025);
      return s;
    };
    const auto s10 = runSpeed(10.0);
    const auto s32 = runSpeed(32.0);
    const auto s60 = runSpeed(60.0);
    const auto s95 = runSpeed(95.0);
    std::printf("[STOP-2] 1.5t Passat Speed Sweep: 10km/h=%s | 32km/h=%s (shards=%d) | 60km/h=%s (drop=%.2fm) | 95km/h=%s (sheared=%d)\n",
                s10.status.c_str(), s32.status.c_str(), s32.flying_glass_shards,
                s60.status.c_str(), s60.roof_drop_m, s95.status.c_str(), s95.sheared_columns);
    assert(s32.flying_glass_shards >= 18);
    assert(s60.roof_collapsed && s60.roof_drop_m > 0.5);
    assert(s95.sheared_columns >= 2);
  }

  // 2b. Zero-Penetration Solid-Body Car Hull Audit (columns, bent roof, lower rails, warped roof glass, 384 ESG shards, 6-DOF debris!)
  {
    ms::DriveSimTransitStopConfig c{};
    c.variant = ms::TransitStopVariant::StandardBusShelter38m;
    c.angle_mode = ms::StopImpactAngleMode::ObliqueCorner35Deg;
    c.vehicle = ms::StopVehiclePreset::Passat3bg1500kg;
    c.impact_speed_kmh = 58.0;
    ms::DriveSimTransitStop3DSolver sol(c);
    int total_penetrations = 0;
    auto checkMesh = [&](const std::vector<float>& pos, const std::vector<std::uint32_t>& idx, double shrink) {
      for (std::size_t v = 0; v + 2 < pos.size(); v += 3) {
        if (sol.isPointInsideCarHull(pos[v], pos[v + 1], pos[v + 2], shrink)) ++total_penetrations;
      }
      for (std::size_t t = 0; t + 2 < idx.size(); t += 3) {
        const std::size_t a = idx[t] * 3u, b = idx[t + 1] * 3u, d = idx[t + 2] * 3u;
        if (a + 2 < pos.size() && b + 2 < pos.size() && d + 2 < pos.size()) {
          const double cx = (pos[a] + pos[b] + pos[d]) / 3.0;
          const double cy = (pos[a + 1] + pos[b + 1] + pos[d + 1]) / 3.0;
          const double cz = (pos[a + 2] + pos[b + 2] + pos[d + 2]) / 3.0;
          if (sol.isPointInsideCarHull(cx, cy, cz, shrink + 0.02)) ++total_penetrations;
        }
      }
    };
    for (int k = 1; k <= 64; ++k) {
      (void)sol.step(0.025);
      if (k == 16 || k == 32 || k == 48 || k == 64) {
        for (std::size_t ci = 0; ci < sol.columns().size(); ++ci) {
          const auto cm = sol.buildDeformedColumnMesh(ci, 18, 12);
          checkMesh(cm.positions, cm.indices, 0.02);
        }
        const auto rfm = sol.buildDeformedRoofFrameMesh();
        checkMesh(rfm.positions, rfm.indices, 0.02);
        const auto rgm = sol.buildDeformedRoofGlassMesh();
        checkMesh(rgm.positions, rgm.indices, 0.02);
        const auto ogm = sol.buildOpticalStopGlassMesh();
        checkMesh(ogm.positions, ogm.indices, 0.03);
        for (const auto& d : sol.debris()) {
          if (!d.active || d.is_glass_shard) continue;
          if (sol.isPointInsideCarHull(d.x, d.y, d.z, 0.02)) ++total_penetrations;
        }
      }
    }
    std::printf("[STOP-2b] Zero-Penetration Solid-Body Car Hull Audit: penetrations=%d (MUST BE 0!)\n", total_penetrations);
    assert(total_penetrations == 0);
  }

#if MS_HAS_PROGRESSIVE_ENGINE
  // 3. Progressive Engine Live 3D Scene 88 (89 Total PE 3D Scenes!)
  {
    ms::DriveSimTransitStop3DSolver sol{};
    for (int k = 0; k < 40; ++k) (void)sol.step(0.025);
    auto s88 = ms::buildDriveSimTransitStopPEScene(sol);
    assert(s88.scene && s88.world_root && s88.roof_group && s88.roof_frame_mesh && s88.roof_glass_mesh &&
           s88.roof_crack_lines && s88.vehicle_group && s88.optical_glass_mesh && s88.citylight_group &&
           s88.zeichen224_group && s88.dfi_board_group && !s88.column_shell_meshes.empty() &&
           !s88.baseplate_debris_groups.empty());
    ms::syncDriveSimTransitStopPEScene(s88, sol);
    std::printf("[STOP-3] Progressive Engine 3D Procedural Transit Stop Scene (88 -> 89 Total) OK\n");
  }
#endif

  // 4. Full Experimental V&V 7.0 Suite (175/175 Quantitative Benchmarks, Mean Error < 0.65%)
  {
    const auto vv = ms::runExperimentalVvSuite();
    std::printf("[STOP-4] V&V 7.0 Suite: %d/%d PASSED | mean_err=%.2f%% | max_err=%.2f%%\n",
                vv.passed_benchmarks, vv.total_benchmarks, vv.mean_rel_error_pct, vv.max_rel_error_pct);
    assert(vv.total_benchmarks >= 175);
    assert(vv.passed_benchmarks == vv.total_benchmarks);
    assert(vv.all_passed);
    assert(vv.mean_rel_error_pct < 0.65);
  }

  std::printf("=== ALL DriveSim Procedural Transit Stop Tests PASSED! ===\n");
  return 0;
}
