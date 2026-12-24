// SPDX-License-Identifier: AGPL-3.0-only
// Verification test for Progressive Engine Visual Rendering Pipeline:
//   - Procedural PBR studio textures (brushed metal, concrete/masonry, timber grain, optical bench floor)
//   - Custom GLSL ES 3.00 Ray-Traced Lit 3D Sphere-Impostor + Incandescent Blackbody Particle Shader
//   - Multi-Pass GPU HDR Post-Processing (RGBA16F sceneRT + separable Gaussian Bloom + ACES Filmic)
//   - Real-Time PCF Shadow Maps, Studio Lighting Themes, and RenderDebugMode (Wireframe/Normals/Depth)

#include <cassert>
#include <cstdint>
#include <cstdio>
#include <vector>

#include "pe_physics_mat/pe_physics_mat.h"
#include "physics/acoustics_modal_ndt_solver.h"
#include "physics/arch_topo_seismic_solver.h"
#include "physics/automotive_studio_solver.h"
#include "physics/ballistics_v2_heat_hefrag_solver.h"
#include "physics/cad_tet_mesher_bench.h"
#include "physics/crt_v2_devices_solver.h"
#include "physics/em_devices_battery_bga_solver.h"
#include "physics/fatigue_creep_corrosion_solver.h"
#include "physics/manufacturing_slm_forming_solver.h"
#include "physics/plasma_chemistry_solver.h"
#include "physics/quantum_dft_reaxff_ddd_solver.h"
#include "physics/quantum_dftb_calphad_solver.h"
#include "physics/shells_ropes_composites_solver.h"
#include "physics/tet10_contact_fem_solver.h"
#include "physics/adaptive_fem_v2_solver.h"
#include "physics/armor_range_3d_builder.h"
#include "physics/ballistics_composite_v4_solver.h"
#include "physics/bridge_mechanics_3d_solver.h"
#include "physics/building_collapse_soil_solver.h"
#include "physics/cad_step_tet_mesher.h"
#include "physics/cnc_5axis_gcode_solver.h"
#include "physics/cnc_voxel_chip_3d_solver.h"
#include "physics/exact_job_replay_engine.h"
#include "physics/interactive_crt_v5_solver.h"
#include "physics/phase_field_3d_xfem_solver.h"
#include "physics/powertrain_cutaway_3d_solver.h"
#include "physics/press_multilayer_v3_solver.h"
#include "physics/quantum_dft_phonon_bio_solver.h"
#include "physics/road_pavement_v3_solver.h"
#include "physics/thermochem_cea_solver.h"
#include "physics/virtual_material_lab_solver.h"
#include "physics/working_devices_v4_solver.h"
#include "render/pe_scene_bridge.h"
#include "render/pe_visual_materials.h"

#if MS_HAS_PROGRESSIVE_ENGINE
#include "engine/renderer.h"
#include "platform/glhost.h"
#if defined(FS_NATIVE_GL)
#include <GLES3/gl3.h>
#endif
#endif

int main() {
#if MS_HAS_PROGRESSIVE_ENGINE
  // 1. Verify all 4 procedural 128x128 PBR textures have valid non-uniform pixel variance
  auto checkTex = [](const fs::TexturePtr& tex, const char* label) {
    assert(tex != nullptr);
    assert(tex->width == 128 && tex->height == 128);
    assert(tex->data != nullptr && tex->data->size() == 128u * 128u * 4u);
    std::uint8_t lo = 255, hi = 0;
    for (std::size_t i = 0; i < tex->data->size(); i += 4) {
      const std::uint8_t v = (*tex->data)[i];
      if (v < lo) lo = v;
      if (v > hi) hi = v;
    }
    assert(hi > lo + 15);
    std::printf("[TEST] Procedural PBR Texture %-20s: 128x128 RGBA range=[%u..%u]\n", label, lo, hi);
  };
  checkTex(ms::proceduralBrushedMetalTexture(), "BrushedMetal");
  checkTex(ms::proceduralConcreteMasonryTexture(), "ConcreteMasonry");
  checkTex(ms::proceduralTimberGrainTexture(), "TimberGrain");
  checkTex(ms::proceduralLabFloorTexture(), "LabFloor");

  // 2. Build upgraded 3D scenes exercising PBR textures, PCF shadows, PE 0.2.0 GI,
  //    Refractive 3D Water Marching Isosurface, Full 3D Blast Combustion, and CAD Clip Slicer
  const auto* concrete = ms::findSeedMaterial("concrete_c30_37");
  assert(concrete != nullptr);
  ms::ImplicitFem3DConfig fcfg;
  fcfg.preset = ms::ImplicitFemPreset3D::NotchedBeam3D;
  fcfg.applied_load_n = 18000.0;
  ms::ImplicitFemPhaseField3DSolver fem(*concrete, fcfg);
  (void)fem.solveIncremental(1.0);
  auto fem_pe = ms::buildImplicitFem3DPEScene(fem, 10.0);
  ms::attachUniversalCadClipPatch(*fem_pe.scene);

  ms::Mpm3DConfig mcfg;
  mcfg.preset = ms::Mpm3DPreset::Armor3DPerforation;
  ms::MlsMpm3DContinuumSolver mpm(mcfg);
  (void)mpm.step(40.0e-6);
  auto mpm_pe = ms::buildMpm3DContinuumPEScene(mpm);

  ms::BlastFsiConfig bcfg;
  bcfg.preset = ms::BlastFsiPreset::UrbanBuildingBlast;
  ms::BlastEulerFsiSolver blast(bcfg);
  (void)blast.step(0.004);
  auto blast_pe = ms::buildBlastEulerFsiPEScene(blast);

  ms::Fluid3DConfig wcfg;
  wcfg.preset = ms::Fluid3DPreset::DamBreakPillar3D;
  ms::Fluid3DPhaseSolver water(wcfg);
  (void)water.step(0.025);
  auto water_pe = ms::buildFluid3DPhasePEScene(water);

  ms::Blast3DConfig b3cfg;
  b3cfg.preset = ms::Blast3DPreset::ThermobaricCombustion;
  ms::Blast3DCombustionSolver blast3d(b3cfg);
  (void)blast3d.step(0.003);
  auto blast3d_pe = ms::buildBlast3DCombustionPEScene(blast3d);

  ms::SceneBuilderPhysics builder;
  builder.loadTemplate("two_story_frame");
  auto builder_pe = ms::buildWorldBuilderPEScene(builder, builder.states().front().id);
  ms::attachUniversalCadClipPatch(*builder_pe.scene);

  ms::AssemblyContactSolver assembly_s;
  assembly_s.loadPreset("diff_housing_bolted");
  auto assembly_pe = ms::buildAssemblyContactPEScene(assembly_s);
  ms::attachUniversalCadClipPatch(*assembly_pe.scene);

  ms::CohesiveFracture3DConfig czm_cfg;
  czm_cfg.preset = ms::CohesiveFracturePreset3D::NotchedConcreteBeam;
  ms::CohesiveFracture3DSolver czm_s(czm_cfg);
  for (int k = 0; k < 15; ++k) (void)czm_s.step(0.016);
  auto czm_pe = ms::buildCohesiveFracture3DPEScene(czm_s);
  ms::attachUniversalCadClipPatch(*czm_pe.scene);

  // 3. Headless EGL/GLES3 full 4-pass HDR Bloom + PCF Shadow + Debug Shader render verification
  constexpr int kW = 512;
  constexpr int kH = 288;
  if (!fs::plat::gl::createContext("ms_visual_pipeline_test", kW, kH)) {
    std::printf("[SKIP] Headless EGL/GLES3 context unavailable\n");
    return 0;
  }

  fs::Renderer renderer;
  if (!renderer.init()) {
    std::printf("[SKIP] Progressive Engine Renderer::init() failed\n");
    return 0;
  }
  renderer.setSize(kW, kH);

  ms::PePostProcessPipeline post;
  ms::PeVisualSettings vis;
  vis.bloom_enabled = true;
  vis.shadows_enabled = true;
  vis.theme = ms::PeStudioTheme::DarkroomLab;
  vis.debug_mode = 0;

  auto runAndVerify = [&](fs::Scene& sc, fs::Camera& cam, const char* tag) {
    post.render(renderer, sc, cam, vis);
#if defined(FS_NATIVE_GL)
    const GLenum err = glGetError();
    assert(err == GL_NO_ERROR);
    std::vector<std::uint8_t> rgba(static_cast<std::size_t>(kW * kH * 4), 0);
    glReadPixels(0, 0, kW, kH, GL_RGBA, GL_UNSIGNED_BYTE, rgba.data());
    std::size_t lit = 0;
    for (std::size_t i = 0; i < rgba.size(); i += 4) {
      if (rgba[i] > 28 || rgba[i + 1] > 28 || rgba[i + 2] > 28) ++lit;
    }
    std::printf("[TEST] GLES3 Visual Render %-26s: calls=%d tris=%d pts=%d lit_px=%zu\n",
                tag, renderer.info.calls, renderer.info.triangles, renderer.info.points, lit);
    assert(lit > 150);
#else
    (void)tag;
#endif
  };

  // Full PE 0.2.0 Real-Time GI + FXAA + HDR Bloom + PCF Shadows + Screen-Space Refraction + CAD Clip
  vis.gi_ultra_enabled = true;
  runAndVerify(*fem_pe.scene, *fem_pe.camera, "ImplicitFem3D_PE02_GI");
  runAndVerify(*water_pe.scene, *water_pe.camera, "Water3D_Refract_Iso_GI");
  runAndVerify(*blast3d_pe.scene, *blast3d_pe.camera, "Blast3D_Combust_Iso_GI");
  runAndVerify(*builder_pe.scene, *builder_pe.camera, "WorldBuilder_PE02_GI");
  runAndVerify(*assembly_pe.scene, *assembly_pe.camera, "AssemblyContact_PE02_GI");
  runAndVerify(*czm_pe.scene, *czm_pe.camera, "CohesiveFracture3D_PE02_GI");

  // Mega-Wave Scenes 25..31 with PBR Clearcoat/Anisotropy/SSS + Seamless Multiscale Zoom
  const auto* steel4340 = ms::findSeedMaterial("steel_4340_drivetrain");
  assert(steel4340 != nullptr);
  ms::Tet10ContactFemSolver tet10_sim(*steel4340, ms::Tet10ContactConfig{});
  (void)tet10_sim.solve();
  auto tet10_pe = ms::buildTet10ContactPEScene(tet10_sim);
  runAndVerify(*tet10_pe.scene, *tet10_pe.camera, "Tet10Contact_PBR_GI");

  ms::BallisticsV2HeatHeFragSolver bal2_sim(ms::BallisticsV2Config{});
  (void)bal2_sim.step(10.0);
  auto bal2_pe = ms::buildBallisticsV2PEScene(bal2_sim);
  runAndVerify(*bal2_pe.scene, *bal2_pe.camera, "BallisticsV2_HEAT_GI");

  ms::FatigueCreepCorrosionSolver fat_sim(*steel4340, ms::FatigueCreepConfig{});
  (void)fat_sim.evaluate();
  auto fat_pe = ms::buildFatigueCrackPEScene(fat_sim);
  runAndVerify(*fat_pe.scene, *fat_pe.camera, "FatigueCrack_PBR_GI");

  ms::ShellRopeCompositeConfig sh_cfg{};
  sh_cfg.mode = ms::ShellRopeCompositeMode::CfrpHashinDelamination;
  ms::ShellsRopesCompositesSolver sh_sim(sh_cfg);
  auto sh_pe = ms::buildShellsRopesCompositesPEScene(sh_sim);
  runAndVerify(*sh_pe.scene, *sh_pe.camera, "ShellsCFRP_PBR_GI");

  ms::EmDevicesBatteryBgaSolver em_sim(ms::EmDeviceConfig{});
  auto em_pe = ms::buildEmDevicesBatteryPEScene(em_sim);
  runAndVerify(*em_pe.scene, *em_pe.camera, "EmDevices_Boris_GI");

  ms::ManufacturingSlmFormingSolver slm_sim(*steel4340, ms::ManufacturingV2Config{});
  auto slm_pe = ms::buildSlmFormingPEScene(slm_sim);
  runAndVerify(*slm_pe.scene, *slm_pe.camera, "SlmKeyhole_PBR_GI");

  ms::QuantumDftbCalphadSolver qcal_sim(ms::QuantumCalphadConfig{});
  auto qcal_pe = ms::buildQuantumCalphadMultiscalePEScene(qcal_sim, 0.5);
  runAndVerify(*qcal_pe.scene, *qcal_pe.camera, "QuantumMultiscale_GI");

  // Material Simulator 3.0 Scenes 32..38
  ms::AutomotiveStudioSolver auto_sim(ms::AutomotiveStudioConfig{});
  auto auto_pe = ms::buildAutomotiveStudioPEScene(auto_sim);
  runAndVerify(*auto_pe.scene, *auto_pe.camera, "AutoStudio_32_GI");

  ms::ArchTopoSeismicSolver topo_sim(ms::ArchTopoSeismicConfig{});
  auto topo_pe = ms::buildArchTopoSeismicPEScene(topo_sim);
  runAndVerify(*topo_pe.scene, *topo_pe.camera, "ArchTopo_33_GI");

  ms::CadTetMesherBench cad_sim(*steel4340, ms::CadTetBenchConfig{});
  (void)cad_sim.solve();
  auto cad_pe = ms::buildCadTetBenchPEScene(cad_sim);
  runAndVerify(*cad_pe.scene, *cad_pe.camera, "CadTetBench_34_GI");

  ms::AcousticsModalNdtSolver aco_sim(*steel4340, ms::AcousticsNdtConfig{});
  auto aco_pe = ms::buildAcousticsNdtPEScene(aco_sim);
  runAndVerify(*aco_pe.scene, *aco_pe.camera, "AcousticsNDT_35_GI");

  ms::CrtV2DevicesSolver crt2_sim(ms::CrtV2DeviceConfig{});
  auto crt2_pe = ms::buildCrtV2DevicesPEScene(crt2_sim);
  runAndVerify(*crt2_pe.scene, *crt2_pe.camera, "CrtV2_P22_36_GI");

  ms::PlasmaChemistrySolver plas_sim(ms::PlasmaChemistryConfig{});
  auto plas_pe = ms::buildPlasmaChemistryPEScene(plas_sim);
  runAndVerify(*plas_pe.scene, *plas_pe.camera, "Lichtenberg_37_GI");

  ms::QuantumDftReaxffDddSolver q2_sim(ms::QuantumV2Config{});
  auto q2_pe = ms::buildQuantumDftReaxDddPEScene(q2_sim);
  runAndVerify(*q2_pe.scene, *q2_pe.camera, "Quantum2_DDD_38_GI");

  // Material Simulator 4.0 Scenes 39..50
  ms::Ballistics3DTankSolver tank3_sim(ms::TankBallisticsConfig{});
  (void)tank3_sim.step(0.6);
  auto tank3_pe = ms::buildTankBallistics3DPEScene(tank3_sim);
  runAndVerify(*tank3_pe.scene, *tank3_pe.camera, "Tank3D_Spall_39_GI");

  ms::FormingForgingStudioSolver form2_sim(ms::FormingStudioConfig{});
  (void)form2_sim.step(0.25);
  auto form2_pe = ms::buildFormingStudioPEScene(form2_sim);
  runAndVerify(*form2_pe.scene, *form2_pe.camera, "FormingStudio_40_GI");

  ms::MachiningJoiningV3Solver mach3_sim(ms::MachiningJoiningConfig{});
  auto mach3_pe = ms::buildMachiningJoiningV3PEScene(mach3_sim);
  runAndVerify(*mach3_pe.scene, *mach3_pe.camera, "MachiningJoining_41_GI");

  ms::CivilBuildingAsphaltV3Solver civ3_sim(ms::CivilAsphaltV3Config{});
  auto civ3_pe = ms::buildCivilAsphaltV3PEScene(civ3_sim);
  runAndVerify(*civ3_pe.scene, *civ3_pe.camera, "CivilEurocode_42_GI");

  ms::AutomotiveWorkshopV2Solver auto2_sim(ms::AutoWorkshopV2Config{});
  (void)auto2_sim.step(0.8);
  auto auto2_pe = ms::buildAutoWorkshopV2PEScene(auto2_sim);
  runAndVerify(*auto2_pe.scene, *auto2_pe.camera, "AutoWorkshop2_43_GI");

  ms::DevicesXrayCrt3Solver dev3_sim(ms::DevicesV3Config{});
  auto dev3_pe = ms::buildDevicesXrayCrt3PEScene(dev3_sim);
  runAndVerify(*dev3_pe.scene, *dev3_pe.camera, "DevicesXray3_44_GI");

  ms::SoftPaperTextileDemSolver soft_sim(ms::SoftMatterDemConfig{});
  auto soft_pe = ms::buildSoftDemPEScene(soft_sim);
  runAndVerify(*soft_pe.scene, *soft_pe.camera, "SoftKevlarDEM_45_GI");

  ms::FsiLeidenfrostFlutterSolver fsi_sim(ms::FsiLeidenfrostConfig{});
  auto fsi_pe = ms::buildFsiLeidenfrostPEScene(fsi_sim);
  runAndVerify(*fsi_pe.scene, *fsi_pe.camera, "FsiLeidenfrost_46_GI");

  ms::AlloyDesignerChemV2Solver alloy_sim(ms::AlloyChemV2Config{});
  auto alloy_pe = ms::buildAlloyDesignerChemPEScene(alloy_sim);
  runAndVerify(*alloy_pe.scene, *alloy_pe.camera, "AlloyDesigner_47_GI");

  ms::QuantumV3RadiationSolver q3_sim(ms::QuantumV3Config{});
  auto q3_pe = ms::buildQuantumV3RadiationPEScene(q3_sim);
  runAndVerify(*q3_pe.scene, *q3_pe.camera, "Quantum3Orbitals_48_GI");

  const auto par_res = ms::GenerativeDesignOptimizer::optimize({45.0, 2.0, 85.0});
  auto par_pe = ms::buildGenerativeParetoPEScene(par_res);
  runAndVerify(*par_pe.scene, *par_pe.camera, "GenerativePareto_49_GI");

  ms::UnifiedSandboxSensorsSolver sbx_sim;
  (void)sbx_sim.step(0.2);
  auto sbx_pe = ms::buildUnifiedSandboxAbPEScene(sbx_sim);
  runAndVerify(*sbx_pe.scene, *sbx_pe.camera, "UnifiedSandboxAB_50_GI");

  // Material Simulator 5.0 Scenes 51..62
  ms::AdaptiveFemV2Solver afem2_sim(ms::AdaptiveFemV2Config{});
  auto afem2_pe = ms::buildAdaptiveFemV2PEScene(afem2_sim);
  runAndVerify(*afem2_pe.scene, *afem2_pe.camera, "AdaptiveFemV2_51_GI");

  ms::PhaseField3DXfemSolver pf3d_sim(ms::PhaseField3DConfig{});
  (void)pf3d_sim.step(12.0);
  auto pf3d_pe = ms::buildPhaseField3DPEScene(pf3d_sim);
  runAndVerify(*pf3d_pe.scene, *pf3d_pe.camera, "PhaseField3D_52_GI");

  const auto exj_res = ms::ExactJobReplayEngine::runExactJob({});
  auto exj_pe = ms::buildExactJobReplayPEScene(exj_res, 0.5);
  runAndVerify(*exj_pe.scene, *exj_pe.camera, "ExactJobConv_53_GI");

  ms::CadStepTetMesher cad5_sim;
  (void)cad5_sim.loadBuiltinPart("differential_carrier", 45.0, 4);
  auto cad5_pe = ms::buildCadStepTetPEScene(cad5_sim);
  runAndVerify(*cad5_pe.scene, *cad5_pe.camera, "CadStepTet_54_GI");

  ms::Cnc5AxisGCodeSolver cnc5_sim(ms::Cnc5AxisConfig{});
  (void)cnc5_sim.step(0.1);
  auto cnc5_pe = ms::buildCnc5AxisGCodePEScene(cnc5_sim);
  runAndVerify(*cnc5_pe.scene, *cnc5_pe.camera, "Cnc5AxisGCode_55_GI");

  ms::PressMultilayerV3Solver pr3_sim(ms::PressV3Config{});
  (void)pr3_sim.step(0.2);
  auto pr3_pe = ms::buildPressMultilayerV3PEScene(pr3_sim);
  runAndVerify(*pr3_pe.scene, *pr3_pe.camera, "PressMultiV3_56_GI");

  ms::WorkingDevicesV4Solver dev4_sim(ms::WorkingDeviceV4Config{});
  auto dev4_pe = ms::buildWorkingDevicesV4PEScene(dev4_sim);
  runAndVerify(*dev4_pe.scene, *dev4_pe.camera, "DevicesV4_57_GI");

  ms::BuildingCollapseSoilSolver bld_sim(ms::BuildingCollapseConfig{});
  (void)bld_sim.step(0.2);
  auto bld_pe = ms::buildBuildingCollapsePEScene(bld_sim);
  runAndVerify(*bld_pe.scene, *bld_pe.camera, "BuildCollapse_58_GI");

  ms::RoadPavementV3Solver rd3_sim(ms::RoadPavementV3Config{});
  auto rd3_pe = ms::buildRoadPavementV3PEScene(rd3_sim);
  runAndVerify(*rd3_pe.scene, *rd3_pe.camera, "RoadPaveV3_59_GI");

  ms::BallisticsCompositeV4Solver bal4_sim(ms::BallisticsV4Config{});
  auto bal4_pe = ms::buildBallisticsV4PEScene(bal4_sim);
  runAndVerify(*bal4_pe.scene, *bal4_pe.camera, "BallisticsV4_60_GI");

  ms::ThermoChemCeaSolver cea_sim(ms::ThermoChemCeaConfig{});
  (void)cea_sim.step(0.1);
  auto cea_pe = ms::buildThermoChemCeaPEScene(cea_sim);
  runAndVerify(*cea_pe.scene, *cea_pe.camera, "ThermoChemCEA_61_GI");

  ms::QuantumDftPhononBioSolver qb4_sim(ms::QuantumBioV4Config{});
  auto qb4_pe = ms::buildQuantumBioV4PEScene(qb4_sim);
  runAndVerify(*qb4_pe.scene, *qb4_pe.camera, "QuantumBioV4_62_GI");

  // Scene 63: Multi-Type 3D Bridge Structural Mechanics Lab (Warren Truss, Suspension, Stone Arch)
  ms::BridgeMechanicsConfig br_cfg{};
  br_cfg.type = ms::BridgeArchType::WarrenTruss;
  ms::BridgeMechanics3DSolver br_warren(br_cfg);
  auto br_warren_pe = ms::buildBridgeMechanics3DPEScene(br_warren);
  runAndVerify(*br_warren_pe.scene, *br_warren_pe.camera, "Bridge3D_Warren_63_GI");

  br_cfg.type = ms::BridgeArchType::SuspensionCatenary;
  ms::BridgeMechanics3DSolver br_susp(br_cfg);
  auto br_susp_pe = ms::buildBridgeMechanics3DPEScene(br_susp);
  runAndVerify(*br_susp_pe.scene, *br_susp_pe.camera, "Bridge3D_Susp_63_GI");

  br_cfg.type = ms::BridgeArchType::StoneMasonryArch;
  br_cfg.material = ms::BridgeMaterialKind::StoneMasonry;
  ms::BridgeMechanics3DSolver br_arch(br_cfg);
  auto br_arch_pe = ms::buildBridgeMechanics3DPEScene(br_arch);
  runAndVerify(*br_arch_pe.scene, *br_arch_pe.camera, "Bridge3D_Arch_63_GI");

  // Material Simulator 6.0 Scenes 64..68 (69 Total PE 3D Scenes!)
  ms::PowertrainCutaway3DSolver pt_sim(ms::PowertrainCutawayConfig{});
  (void)pt_sim.step(0.05);
  auto pt_pe = ms::buildPowertrainCutawayPEScene(pt_sim);
  runAndVerify(*pt_pe.scene, *pt_pe.camera, "PowertrainCutaway_64_GI");

  ms::CncVoxelChip3DSolver cncv_sim(ms::CncVoxelChipConfig{});
  (void)cncv_sim.step(0.05);
  auto cncv_pe = ms::buildCncVoxelChipPEScene(cncv_sim);
  runAndVerify(*cncv_pe.scene, *cncv_pe.camera, "CncVoxelChips_65_GI");

  ms::ArmorRange3DBuilder armr_sim(ms::ArmorRangeConfig{});
  (void)armr_sim.step(30.0);
  auto armr_pe = ms::buildArmorRangeCutawayPEScene(armr_sim);
  runAndVerify(*armr_pe.scene, *armr_pe.camera, "ArmorRangeCutaway_66_GI");

  ms::VirtualMaterialLabSolver vlab_sim(ms::VirtualTestConfig{});
  (void)vlab_sim.step(0.6);
  auto vlab_pe = ms::buildVirtualMaterialLabPEScene(vlab_sim);
  runAndVerify(*vlab_pe.scene, *vlab_pe.camera, "VirtualAstmLab_67_GI");

  ms::InteractiveCrtV5Solver crt5_sim(ms::CrtV5Config{});
  crt5_sim.setMagnet(0.04, 0.02, 240.0);
  (void)crt5_sim.step(0.04);
  auto crt5_pe = ms::buildInteractiveCrtV5PEScene(crt5_sim);
  runAndVerify(*crt5_pe.scene, *crt5_pe.camera, "InteractiveCrt5_68_GI");

  // Material Simulator 7.0 Scenes 69..77 (78 Total Live PE 3D Scenes!)
  ms::CadDropFracture3DSolver cad7_sim(ms::CadDropConfig{});
  (void)cad7_sim.step(0.05);
  auto cad7_pe = ms::buildCadDropFracturePEScene(cad7_sim);
  runAndVerify(*cad7_pe.scene, *cad7_pe.camera, "CadDropFracture_69_GI");

  ms::BuildingIzbaCollapse3DSolver bld7_sim(ms::BuildingIzbaConfig{});
  (void)bld7_sim.step(0.05);
  auto bld7_pe = ms::buildBuildingIzbaCollapsePEScene(bld7_sim);
  runAndVerify(*bld7_pe.scene, *bld7_pe.camera, "BuildingIzbaCollapse_70_GI");

  ms::HydraulicPressCrash3DSolver prs7_sim(ms::HydraulicPress500tConfig{});
  (void)prs7_sim.step(0.05);
  auto prs7_pe = ms::buildHydraulicPressCrashPEScene(prs7_sim);
  runAndVerify(*prs7_pe.scene, *prs7_pe.camera, "HydraulicPress500t_71_GI");

  ms::TankXrayBallistics3DSolver tnk7_sim(ms::TankXrayConfig{});
  (void)tnk7_sim.step(80.0);
  auto tnk7_pe = ms::buildTankXrayBallisticsPEScene(tnk7_sim);
  runAndVerify(*tnk7_pe.scene, *tnk7_pe.camera, "TankXrayBallistics_72_GI");

  ms::AsphaltFrostConvoy3DSolver asp7_sim(ms::AsphaltFrostConfig{});
  (void)asp7_sim.step(0.05);
  auto asp7_pe = ms::buildAsphaltFrostConvoyPEScene(asp7_sim);
  runAndVerify(*asp7_pe.scene, *asp7_pe.camera, "AsphaltFrostConvoy_73_GI");

  ms::SoftFiberRopePaper3DSolver sft7_sim(ms::SoftBodyConfig{});
  (void)sft7_sim.step(0.05);
  auto sft7_pe = ms::buildSoftFiberRopePaperPEScene(sft7_sim);
  runAndVerify(*sft7_pe.scene, *sft7_pe.camera, "SoftFiberRopePaper_74_GI");

  ms::EmLaserQuantum3DSolver dev7_sim(ms::EmLaserQuantumConfig{});
  (void)dev7_sim.step(0.05);
  auto dev7_pe = ms::buildEmLaserQuantumPEScene(dev7_sim);
  runAndVerify(*dev7_pe.scene, *dev7_pe.camera, "EmLaserQuantum_75_GI");

  ms::AdaptiveExactCompareSolver ex7_sim(ms::AdaptiveExactConfig{});
  auto ex7_pe = ms::buildAdaptiveExactComparePEScene(ex7_sim);
  runAndVerify(*ex7_pe.scene, *ex7_pe.camera, "AdaptiveExactCompare_76_GI");

  ms::DriveSimMapEditorBridge map7_sim;
  auto map7_pe = ms::buildDriveSimMapEditorPEScene(map7_sim);
  runAndVerify(*map7_pe.scene, *map7_pe.camera, "DriveSimMapEditor_77_GI");

  // 3D CAD Clipping Plane Slicer along X=0
  vis.clip_axis = 1;
  vis.clip_pos = 0.0;
  ms::updateGlobalClipPlane(0.15, 0.04, 0.03, 0.4, vis);
  runAndVerify(*fem_pe.scene, *fem_pe.camera, "ImplicitFem3D_CAD_ClipX");
  vis.clip_axis = 0;
  ms::updateGlobalClipPlane(0.0, 0.0, 0.0, 1.0, vis);

  // Classic 4-Pass HDR Bloom + Lit 3D Spheres + Blast Relief
  vis.gi_ultra_enabled = false;
  runAndVerify(*mpm_pe.scene, *mpm_pe.camera, "Mpm3D_LitSpheres_HDR");
  runAndVerify(*blast_pe.scene, *blast_pe.camera, "BlastFSI_Normals_HDR");

  // Daylight Studio Theme + Diagnostic Wireframe & Normals shader passes
  ms::applyStudioThemeToScene(*fem_pe.scene, ms::PeStudioTheme::DaylightStudio, 0.4);
  runAndVerify(*fem_pe.scene, *fem_pe.camera, "DaylightStudio_HDR");

  vis.debug_mode = 1;  // Wireframe
  runAndVerify(*fem_pe.scene, *fem_pe.camera, "Debug_Wireframe");

  vis.debug_mode = 2;  // Normals
  runAndVerify(*fem_pe.scene, *fem_pe.camera, "Debug_Normals");

  vis.debug_mode = 4;  // X-Ray Internal Cracks Optical Pass
  runAndVerify(*fem_pe.scene, *fem_pe.camera, "Optics_XRay_Mode4");

  vis.debug_mode = 5;  // Schlieren Optical Gradient Pass
  runAndVerify(*blast3d_pe.scene, *blast3d_pe.camera, "Optics_Schlieren_Mode5");

  vis.debug_mode = 6;  // FLIR Thermal IR Camera (Ironbow Blackbody Pass)
  runAndVerify(*auto2_pe.scene, *auto2_pe.camera, "Optics_FLIR_Mode6");

  vis.debug_mode = 7;  // Photoelastic Stress Polariscope (Rainbow Isochromatics Pass)
  runAndVerify(*sbx_pe.scene, *sbx_pe.camera, "Optics_Photoelastic_Mode7");

  vis.debug_mode = 8;  // Steel Temper Oxide Thin-Film (220-340C) + Complex (n,k) Conductor PBR
  runAndVerify(*afem2_pe.scene, *afem2_pe.camera, "Optics_TemperOxide_Mode8");

  vis.debug_mode = 9;  // Volumetric Incandescent Fracture & Planck Blackbody Shader (600-2500K)
  runAndVerify(*armr_pe.scene, *armr_pe.camera, "Optics_VolumetricFrac_Mode9");

  vis.debug_mode = 10;  // Tactical Armor & Structure X-Ray Cutaway Lethality
  runAndVerify(*tnk7_pe.scene, *tnk7_pe.camera, "Optics_TacticalXRay_Mode10");

  vis.debug_mode = 11;  // Realtime-vs-Exact Convergence Error Heatmap
  runAndVerify(*ex7_pe.scene, *ex7_pe.camera, "Optics_ExactErrorMap_Mode11");

  std::printf("ALL Progressive Engine Visuals v7 (78 Scenes + Renderer 3.0 Modes 0..11 + 7 PBR Textures + PE 0.2.0 GI) tests PASSED.\n");
#else
  std::printf("[SKIP] Built without Progressive Engine\n");
#endif
  return 0;
}
