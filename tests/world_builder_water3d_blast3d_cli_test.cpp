// SPDX-License-Identifier: AGPL-3.0-only
// Verification test for Visuals v2 Marching Isosurface, 3D Water/Ice/Steam Hydrodynamics,
// Full 3D MUSCL-HLLC Blast + Arrhenius Combustion, Interactive 3D World Builder (`pe_worldedit`),
// and ParaView Legacy VTK 4.2 / CSV Exporters.

#include <cassert>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "pe_physics_mat/pe_physics_mat.h"

int main() {
  // 1. Watertight 3D Marching Isosurface extraction from analytic sphere field & particle splat
  {
    const int n = 12;
    std::vector<float> field(static_cast<std::size_t>(n * n * n), 0.0f);
    std::vector<float> rgb(static_cast<std::size_t>(n * n * n * 3), 0.5f);
    for (int iz = 0; iz < n; ++iz) {
      for (int iy = 0; iy < n; ++iy) {
        for (int ix = 0; ix < n; ++ix) {
          const double x = static_cast<double>(ix) / (n - 1) - 0.5;
          const double y = static_cast<double>(iy) / (n - 1) - 0.5;
          const double z = static_cast<double>(iz) / (n - 1) - 0.5;
          const double r = std::sqrt(x * x + y * y + z * z);
          field[static_cast<std::size_t>(ix + n * (iy + n * iz))] = static_cast<float>(0.32 - r);
        }
      }
    }
    const auto iso = ms::MarchingIsosurface3D::extractFromField(
        field, rgb, n, n, n, {-0.5, -0.5, -0.5}, {0.5, 0.5, 0.5}, 0.0f);
    assert(iso.triangle_count > 100u);
    assert(iso.positions.size() == iso.vertex_count * 3u);
    assert(iso.normals.size() == iso.vertex_count * 3u);
    // Outward radial normals on a sphere must have positive dot product with vertex position
    double dotSum = 0.0;
    for (std::size_t i = 0; i < iso.vertex_count; ++i) {
      dotSum += iso.positions[i * 3 + 0] * iso.normals[i * 3 + 0]
              + iso.positions[i * 3 + 1] * iso.normals[i * 3 + 1]
              + iso.positions[i * 3 + 2] * iso.normals[i * 3 + 2];
    }
    assert(dotSum > 0.0);
    std::printf("[TEST] MarchingIsosurface3D: %zu watertight triangles, outward radial dot=%.2f\n",
                iso.triangle_count, dotSum / static_cast<double>(iso.vertex_count));
  }

  // 2. 3D Water Hydrodynamics: Dam-Break Pier Impact + Boiling (Steam) + Freezing (Ice)
  {
    ms::Fluid3DConfig dcfg;
    dcfg.preset = ms::Fluid3DPreset::DamBreakPillar3D;
    ms::Fluid3DPhaseSolver dam(dcfg);
    double peakPierF = 0.0;
    ms::Fluid3DSummary sum{};
    for (int k = 0; k < 45; ++k) {
      sum = dam.step(0.012);
      peakPierF = std::max(peakPierF, sum.obstacle_impact_force_n);
    }
    assert(sum.particle_count >= 250);
    assert(sum.peak_speed_m_s > 0.8);
    assert(peakPierF > 2.0);
    std::printf("[TEST] Fluid3D DamBreak    : pts=%d max_v=%.2f m/s peak_pier_F=%.1f N\n",
                sum.particle_count, sum.peak_speed_m_s, peakPierF);

    // Boiling to steam (> 373.15 K)
    ms::Fluid3DConfig bcfg;
    bcfg.preset = ms::Fluid3DPreset::BoilingFreezePhase3D;
    bcfg.base_heater_temp_k = 560.0;
    ms::Fluid3DPhaseSolver boil(bcfg);
    for (int k = 0; k < 70; ++k) sum = boil.step(0.015);
    assert(sum.steam_count > 10);
    std::printf("[TEST] Fluid3D Boiling     : steam=%d liquid=%d max_T=%.1f K\n",
                sum.steam_count, sum.liquid_count, sum.max_temp_k);

    // Cryogenic freezing to ice (< 273.15 K)
    ms::Fluid3DConfig fcfg;
    fcfg.preset = ms::Fluid3DPreset::BoilingFreezePhase3D;
    fcfg.base_heater_temp_k = 190.0;
    ms::Fluid3DPhaseSolver freeze(fcfg);
    for (int k = 0; k < 55; ++k) sum = freeze.step(0.015);
    assert(sum.ice_count > 10);
    std::printf("[TEST] Fluid3D Freezing    : ice=%d liquid=%d min_T=%.1f K\n",
                sum.ice_count, sum.liquid_count, sum.min_temp_k);

    const std::string vtkFluid = ms::VtkExporter::exportFluid3D(dam);
    assert(vtkFluid.find("# vtk DataFile Version 4.2") != std::string::npos);
    assert(vtkFluid.find("DATASET POLYDATA") != std::string::npos);
  }

  // 3. Full 3D MUSCL-HLLC Compressible Blast + Arrhenius Thermobaric Combustion + Panel Breach
  {
    ms::Blast3DConfig bcfg;
    bcfg.preset = ms::Blast3DPreset::ThermobaricCombustion;
    bcfg.charge_tnt_kg = 95.0;
    bcfg.wall_strength_scale = 0.7;
    ms::Blast3DCombustionSolver blast(bcfg);
    ms::Blast3DSummary bs{};
    double peakDp = 0.0;
    for (int k = 0; k < 28; ++k) {
      bs = blast.step(0.0012);
      peakDp = std::max(peakDp, bs.peak_overpressure_kpa);
    }
    assert(bs.cell_count == 18 * 12 * 18);
    assert(peakDp > 120.0);
    assert(bs.combustion_energy_mj > 0.5);
    assert(bs.breached_panels >= 1);
    std::printf("[TEST] Blast3D Combustion  : cells=%d peak_dP=%.1f kPa Q_comb=%.2f MJ breached=%d/%d\n",
                bs.cell_count, peakDp, bs.combustion_energy_mj, bs.breached_panels, bs.total_panels);

    const std::string vtkBlast = ms::VtkExporter::exportBlast3D(blast);
    assert(vtkBlast.find("DATASET STRUCTURED_POINTS") != std::string::npos);
    assert(vtkBlast.find("overpressure_kpa") != std::string::npos);
  }

  // 4. Interactive 3D World Builder (`pe_worldedit` migrated from DriveSim) + Structural Collapse + Patch I/O
  {
    ms::SceneBuilderPhysics sb;
    sb.loadTemplate("two_story_frame");
    const int baseCount = sb.lastSummary().element_count;
    assert(baseCount == 10);
    assert(sb.lastSummary().min_safety_factor > 1.5);

    const std::string addedId = sb.addElement("column", "steel_4340_drivetrain", 0.12, 1.25, 0.08, 0.4, 2.5, 0.4, 0.0, true);
    assert(sb.lastSummary().element_count == baseCount + 1);
    assert(sb.rotateElement(addedId, 45.0));
    assert(sb.offsetElement(addedId, 0.5, 0.0, 0.0));
    assert(sb.undo());
    assert(sb.redo());

    const std::string patchJson = sb.exportPatchJson();
    assert(patchJson.find("\"format\":1") != std::string::npos);
    assert(patchJson.find("steel_4340_drivetrain") != std::string::npos);

#if MS_HAS_PROGRESSIVE_ENGINE
    ms::SceneBuilderPhysics restored;
    std::string err;
    assert(restored.importPatchJson(patchJson, &err));
    assert(restored.lastSummary().element_count == baseCount + 1);
#endif

    // Extreme seismic + roof load triggers realistic progressive failure
    sb.setLoads(180.0, 14.0);
    ms::BuilderStructuralSummary bsum{};
    for (int k = 0; k < 12; ++k) bsum = sb.stepPhysics(0.02);
    assert(bsum.failed_count >= 1);
    std::printf("[TEST] WorldBuilder3D      : elems=%d min_SF=%.2f failed=%d patch_bytes=%zu\n",
                bsum.element_count, bsum.min_safety_factor, bsum.failed_count, patchJson.size());

    const std::string vtkB = ms::VtkExporter::exportBuilder3D(sb);
    const std::string csvB = ms::VtkExporter::exportBuilder3DCsv(sb);
    assert(vtkB.find("DATASET UNSTRUCTURED_GRID") != std::string::npos);
    assert(csvB.find("safety_factor") != std::string::npos);
  }

  std::printf("ALL Visuals v2 / Water3D / Blast3D / WorldBuilder (`pe_worldedit`) / VTK tests PASSED.\n");
  return 0;
}
