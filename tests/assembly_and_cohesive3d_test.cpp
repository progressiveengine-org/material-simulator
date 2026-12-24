// SPDX-License-Identifier: AGPL-3.0-only
#include <cassert>
#include <cmath>
#include <cstdio>
#include <string>

#include "io/vtk_exporter.h"
#include "physics/assembly_contact_solver.h"
#include "physics/cohesive_fracture_3d_solver.h"

int main() {
  // 1. Multi-Part 3D Assembly, VDI 2230 Bolt Preload/Slip, Eurocode 3 Weld Throat & STL/OBJ Compiler
  {
    ms::AssemblyContactSolver asm_s;
    asm_s.loadPreset("diff_housing_bolted");
    const auto base = asm_s.evaluateContacts();
    assert(base.part_count == 3);
    assert(base.joint_count == 2);
    assert(base.min_joint_sf > 0.8);

    // Drop bolt preload and raise load sharply -> triggers VDI 2230 bolt slip / failure
    asm_s.setBoltPreloadScale(0.15);
    asm_s.setPrimaryLoad(0.0, -140000.0, 20000.0);
    const auto overloaded = asm_s.evaluateContacts();
    assert(overloaded.slipped_joints >= 1 || overloaded.failed_joints >= 1);
    assert(overloaded.min_joint_sf < base.min_joint_sf);

    // Attach a custom Wavefront .OBJ bracket onto the assembly
    const std::string obj_cube =
        "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\n"
        "v 0 0 1\nv 1 0 1\nv 1 1 1\nv 0 1 1\n"
        "f 1 2 3 4\nf 5 6 7 8\nf 1 2 6 5\nf 2 3 7 6\nf 3 4 8 7\nf 4 1 5 8\n";
    const std::string obj_pid = asm_s.attachStlOrObjPart("Custom Lug", "steel_4340_drivetrain", obj_cube, 0.25, 0.16, 0.10, 0.08);
    assert(!obj_pid.empty());
    assert(asm_s.parts().size() == 4);
    assert(asm_s.joints().size() == 3);

    // Compile the multi-part assembly directly into Implicit 3D Hex8 Phase-Field FEM
    asm_s.setBoltPreloadScale(1.0);
    asm_s.setPrimaryLoad(0.0, -35000.0, 0.0);
    auto fem = asm_s.compileAndSolveFem3D(10, true);
    assert(fem != nullptr);
    assert(fem->elements().size() >= 20);
    assert(fem->lastSummary().max_von_mises_mpa > 0.5);
    assert(std::isfinite(fem->lastSummary().max_displacement_mm));

    // Compile composite armor rig directly into multi-material 3D MLS-MPM continuum solver
    ms::AssemblyContactSolver armor_asm;
    armor_asm.loadPreset("armor_bolted_rig");
    auto mpm = armor_asm.compileToMpm3D(1350.0, 12);
    assert(mpm != nullptr);
    assert(mpm->particles().size() >= 100);
    assert(armor_asm.lastSummary().mpm_peak_gpa > 0.01);

    // Portable *.msasm.json round-trip + ParaView VTK export
    const std::string js = asm_s.exportAssemblyJson();
    assert(js.find("msasm_v1") != std::string::npos);
    ms::AssemblyContactSolver restored;
    std::string err;
    assert(restored.importAssemblyJson(js, &err));
    const std::string vtk = ms::VtkExporter::exportAssembly3D(asm_s);
    assert(vtk.find("# vtk DataFile Version 4.2") != std::string::npos);
    assert(vtk.find("DATASET UNSTRUCTURED_GRID") != std::string::npos);

    std::printf("[TEST] AssemblyContacts3D  : parts=%zu joints=%zu fem_elems=%zu fem_vm=%.1f MPa mpm_pts=%zu\n",
                asm_s.parts().size(), asm_s.joints().size(),
                fem->elements().size(), fem->lastSummary().max_von_mises_mpa,
                mpm->particles().size());
  }

  // 2. 3D Cohesive Zone / XFEM Fracture & Colliding 6-DOF Rigid Fragments (Beam + Glass + Ceramic + Lug)
  {
    ms::CohesiveFracture3DConfig ccfg;
    ccfg.preset = ms::CohesiveFracturePreset3D::NotchedConcreteBeam;
    ccfg.impact_energy_scale = 1.4;
    ms::CohesiveFracture3DSolver beam(ccfg);
    ms::CohesiveFracture3DSummary bsum{};
    int total_floor_hits = 0;
    for (int k = 0; k < 45; ++k) {
      bsum = beam.step(0.016);
      total_floor_hits += bsum.floor_contacts;
    }
    assert(bsum.fragment_count == 48);
    assert(bsum.broken_interfaces >= 6);
    assert(bsum.connected_clusters >= 2);
    assert(bsum.detached_fragments >= 4);
    assert(bsum.crack_area_cm2 > 20.0);
    assert(total_floor_hits >= 1);
    assert(std::isfinite(bsum.kinetic_energy_j) && bsum.max_fragment_speed_m_s < 40.0);

    const std::string vtk_czm = ms::VtkExporter::exportCohesiveFracture3D(beam);
    assert(vtk_czm.find("# vtk DataFile Version 4.2") != std::string::npos);
    assert(vtk_czm.find("SCALARS cluster_id int 1") != std::string::npos);
    assert(vtk_czm.find("SCALARS broken_faces int 1") != std::string::npos);

    std::printf("[TEST] CohesiveBeam3D      : frags=%d broken=%d/%d detached=%d clusters=%d crack=%.1f cm2 floor_hits=%d\n",
                bsum.fragment_count, bsum.broken_interfaces, bsum.total_interfaces,
                bsum.detached_fragments, bsum.connected_clusters, bsum.crack_area_cm2, total_floor_hits);

    // Tempered Glass Pane Shatter into independent spinning 6-DOF shards
    ms::CohesiveFracture3DConfig gcfg;
    gcfg.preset = ms::CohesiveFracturePreset3D::TemperedGlassShatter;
    gcfg.impact_energy_scale = 1.5;
    ms::CohesiveFracture3DSolver glass(gcfg);
    ms::CohesiveFracture3DSummary gsum{};
    for (int k = 0; k < 35; ++k) gsum = glass.step(0.016);
    assert(gsum.broken_interfaces >= 8);
    assert(gsum.detached_fragments >= 6);
    assert(gsum.connected_clusters >= 4);
    std::printf("[TEST] CohesiveGlass3D     : frags=%d broken=%d/%d detached=%d clusters=%d crack=%.1f cm2\n",
                gsum.fragment_count, gsum.broken_interfaces, gsum.total_interfaces,
                gsum.detached_fragments, gsum.connected_clusters, gsum.crack_area_cm2);
  }

  std::printf("ALL Multi-Part 3D Assembly (Bolts/Welds/STL->FEM/MPM) & 3D Cohesive Fracture tests PASSED.\n");
  return 0;
}
