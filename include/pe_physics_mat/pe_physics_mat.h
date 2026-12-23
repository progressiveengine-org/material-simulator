// SPDX-License-Identifier: AGPL-3.0-only
// Clean additive integration facade (`pe_materials` / `pe_physics_mat`) for
// Progressive Engine host applications (`driving-simulator.cpp`, `body-simulator`,
// and `material-simulator`) with zero breaking changes to `pe_engine`.
#pragma once

#include "core/invariants.h"
#include "materials/constitutive_models.h"
#include "materials/material_registry.h"
#include "materials/material_spec.h"
#include "physics/ballistics_armor_solver.h"
#include "physics/bending_crack_forecast.h"
#include "physics/civil_asphalt_blast_solver.h"
#include "physics/continuum_fem_fracture_solver.h"
#include "physics/crt_electron_optics_solver.h"
#include "physics/drivetrain_gear_solver.h"
#include "physics/hpdc_solidification_solver.h"
#include "physics/mpm_and_3d_plasticity_solver.h"
#include "physics/multiphysics_continuum_extensions.h"
#include "physics/progressive_fracture_solver.h"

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
using ::ms::MlsMpm2DSolver;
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

/// Semantic compatibility version for additive Progressive Engine module checks.
inline constexpr int kPePhysicsMatAbiMajor = 0;
inline constexpr int kPePhysicsMatAbiMinor = 1;

}  // namespace pe::physics_mat
