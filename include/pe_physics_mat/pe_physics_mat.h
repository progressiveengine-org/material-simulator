// SPDX-License-Identifier: AGPL-3.0-only
// Clean additive integration facade (`pe_materials` / `pe_physics_mat`) for
// Progressive Engine host applications (`driving-simulator.cpp`, `body-simulator`,
// and `material-simulator`) with zero breaking changes to `pe_engine`.
#pragma once

#include "core/invariants.h"
#include "io/vtk_exporter.h"
#include "materials/constitutive_models.h"
#include "materials/material_registry.h"
#include "materials/material_spec.h"
#include "physics/architecture_3d_solver.h"
#include "physics/atomistic_eam_tersoff_cpfem_solver.h"
#include "physics/ballistics_armor_solver.h"
#include "physics/bending_crack_forecast.h"
#include "physics/blast_3d_combustion_solver.h"
#include "physics/blast_euler_fsi_solver.h"
#include "physics/civil_asphalt_blast_solver.h"
#include "physics/cnc_contour_3d_solver.h"
#include "physics/continuum_fem_fracture_solver.h"
#include "physics/crt_electron_optics_solver.h"
#include "physics/drivetrain_gear_solver.h"
#include "physics/electromagnetics_fdtd_solver.h"
#include "physics/fluid_3d_phase_solver.h"
#include "physics/hpdc_solidification_solver.h"
#include "physics/implicit_fem_phase_field_3d.h"
#include "physics/manufacturing_fibers_solver.h"
#include "physics/maxwell_3d_pic_induction_solver.h"
#include "physics/mpm_3d_continuum_solver.h"
#include "physics/mpm_and_3d_plasticity_solver.h"
#include "physics/mpm_ballistics_impact_solver.h"
#include "physics/mpm_metal_cutting_solver.h"
#include "physics/multiphysics_continuum_extensions.h"
#include "physics/multiscale_cpfem_md_dft_solver.h"
#include "physics/progressive_fracture_solver.h"
#include "physics/scene_builder_physics.h"
#include "physics/unified_multiphysics_kernel.h"
#include "render/marching_cubes_3d.h"

namespace pe::physics_mat {

// Core material database & verified literature registry
using ::ms::MaterialClass;
using ::ms::MaterialRegistry;
using ::ms::MaterialSpec;
using ::ms::PhysicalInvariants;
using ::ms::SimulationMode;
using ::ms::findSeedMaterial;
using ::ms::seedMaterialCatalog;

// Constitutive models (Johnson-Cook, Mie-Gruneisen, JH-2, Archard/Basquin)
using ::ms::ArchardFatigueParams;
using ::ms::JohnsonCookParams;
using ::ms::JohnsonHolmquist2Params;
using ::ms::MieGruneisenEOS;
using ::ms::findArchardFatigue;
using ::ms::findJH2Ceramic;
using ::ms::findJohnsonCook;
using ::ms::findMieGruneisen;

// DriveSim upstream-ready vehicle & pavement physics
using ::ms::AsphaltPavementSpec;
using ::ms::AsphaltRuttingResult;
using ::ms::GearPairSpec;
using ::ms::GearStressWearResult;
using ::ms::HyperelasticRubberSpec;
using ::ms::RubberUniaxialState;
using ::ms::evaluateAsphaltPronyRutting;
using ::ms::evaluateGearPairStressWear;
using ::ms::evaluateMullinsRubberUniaxial;

// Body Simulator / armor / civil / multiphysics continuum solvers
using ::ms::ArmorLayerSpec;
using ::ms::ContinuumFem2DSolver;
using ::ms::ContinuumTet3DSolver;
using ::ms::CoupledThermomechanical2DSolver;
using ::ms::HeBlastMottResult;
using ::ms::JwlExplosiveSpec;
using ::ms::MasonryWallSimulator;
using ::ms::BallisticImpactPreset;
using ::ms::BallisticPhase;
using ::ms::MlsMpm2DSolver;
using ::ms::MlsMpmBallisticsImpactSolver;
using ::ms::MpmBallisticsConfig;
using ::ms::parseBallisticPreset;
using ::ms::OrthotropicTimberSpec;
using ::ms::ProjectileSpec;
using ::ms::RcSlabResult;
using ::ms::RcSlabSpec;
using ::ms::TerminalBallisticsResult;
using ::ms::Tet3DPlasticFractureSolver;
using ::ms::TillotsonSpec;
using ::ms::evaluateHeBlastAndMott;
using ::ms::evaluateJwlPressurePa;
using ::ms::evaluateOrthotropicTimberBeam;
using ::ms::evaluateReinforcedConcreteSlab;
using ::ms::evaluateTerminalImpact;
using ::ms::evaluateTillotsonPressurePa;
using ::ms::findJwlExplosive;
using ::ms::findSeedProjectile;
using ::ms::findTillotsonMaterial;

// Phase 6-8: Metal milling/chips, press brake, Cosserat rope/paper, EM FDTD/JA, CPFEM/MD/DFT
using ::ms::AnisotropicPaperSpec;
using ::ms::CosseratRopeSolver;
using ::ms::CpfemPolycrystalSpec;
using ::ms::DftCubicCrystalSpec;
using ::ms::JilesAthertonSpec;
using ::ms::MaxwellFdtd2DSolver;
using ::ms::MetalCuttingSpec;
using ::ms::MetalMillingWorkpieceSolver;
using ::ms::ArchElement3D;
using ::ms::ArchPreset3D;
using ::ms::ArchSandbox3DConfig;
using ::ms::Architecture3DSolver;
using ::ms::CncContour3DConfig;
using ::ms::CncContour3DSolver;
using ::ms::CncToolpathPreset;
using ::ms::CrtColorTriadResult;
using ::ms::CrtExternalMagnet;
using ::ms::simulateColorCrtTriad;
using ::ms::simulateCrtElectronBeamWithMagnet;
using ::ms::CsrMatrix;
using ::ms::ImplicitFem3DConfig;
using ::ms::ImplicitFem3DSummary;
using ::ms::ImplicitFemPhaseField3DSolver;
using ::ms::ImplicitFemPreset3D;
using ::ms::MlsMpm3DContinuumSolver;
using ::ms::Mpm3DConfig;
using ::ms::Mpm3DPhase;
using ::ms::Mpm3DPreset;
using ::ms::Mpm3DSummary;
using ::ms::Svd3x3Result;
using ::ms::computeSvd3x3;
using ::ms::parseImplicitFemPreset3D;
using ::ms::parseMpm3DPreset;
using ::ms::solveCsrPcg;
using ::ms::BlastEulerFsiSolver;
using ::ms::BlastFsiConfig;
using ::ms::BlastFsiPanel;
using ::ms::BlastFsiPreset;
using ::ms::BlastFsiSummary;
using ::ms::Maxwell3DConfig;
using ::ms::Maxwell3DPicInductionSolver;
using ::ms::Maxwell3DPreset;
using ::ms::Maxwell3DSummary;
using ::ms::PicParticle3D;
using ::ms::parseBlastFsiPreset;
using ::ms::parseMaxwell3DPreset;
using ::ms::Atom3D;
using ::ms::AtomisticMd3DConfig;
using ::ms::AtomisticMd3DSolver;
using ::ms::AtomisticMd3DSummary;
using ::ms::AtomisticPotentialKind;
using ::ms::FftCpfem3DConfig;
using ::ms::FftCpfem3DSummary;
using ::ms::FftCpfemPolycrystal3DSolver;
using ::ms::FidelityErrorReport;
using ::ms::Blast3DCombustionSolver;
using ::ms::Blast3DConfig;
using ::ms::Blast3DPreset;
using ::ms::Blast3DSummary;
using ::ms::BuilderElementState;
using ::ms::BuilderStructuralSummary;
using ::ms::Fluid3DConfig;
using ::ms::Fluid3DPhaseSolver;
using ::ms::Fluid3DPreset;
using ::ms::Fluid3DSummary;
using ::ms::FluidPhaseState;
using ::ms::IsosurfaceMesh3D;
using ::ms::MarchingIsosurface3D;
using ::ms::SceneBuilderPhysics;
using ::ms::VtkExporter;
using ::ms::parseBlast3DPreset;
using ::ms::parseFluid3DPreset;
using ::ms::UnifiedMultiphysicsConfig;
using ::ms::UnifiedMultiphysicsKernel;
using ::ms::UnifiedMultiphysicsState;
using ::ms::UpscaledMaterialResult;
using ::ms::evaluateMultiphysicsErrorBounds;
using ::ms::parseAtomisticPotential;
using ::ms::runFullMultiscaleUpscaling;
using ::ms::CuttingToolMode;
using ::ms::MlsMpmMetalCuttingSolver;
using ::ms::parseArchPreset3D;
using ::ms::parseCncToolpathPreset;
using ::ms::MpmMetalCuttingConfig;
using ::ms::MolecularDynamicsLatticeSolver;
using ::ms::PressBrakeSpec;
using ::ms::computeSkinDepthM;
using ::ms::evaluateAnisotropicPaperTear;
using ::ms::evaluateCpfemPolycrystal;
using ::ms::evaluateJilesAthertonLoop;
using ::ms::evaluateMetalCutting;
using ::ms::evaluatePressBrakeSpringback;
using ::ms::upscaleDftCubicTensor;

/// Semantic compatibility version for additive Progressive Engine module checks.
inline constexpr int kPePhysicsMatAbiMajor = 0;
inline constexpr int kPePhysicsMatAbiMinor = 1;

}  // namespace pe::physics_mat
