// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <string_view>
#include <vector>

#include "materials/material_spec.h"

namespace ms {

enum class FatigueCreepPreset : std::uint8_t {
  GearToothFatigue = 0,     // Differential gear tooth root Paris-Erdogan + multiaxial Fatemi-Socie life
  CrankshaftFillet = 1,     // Automotive crankshaft journal combined bending + torsion fatigue
  BridgeWeldCorrosion = 2,  // Marine steel bridge girder weld: pitting corrosion + SCC + Paris crack growth
  TurbineBladeCreep = 3,    // High-T Norton-Bailey creep + Larson-Miller rupture life of hot alloy
};

struct CrackGrowthPoint {
  double cycles = 0.0;
  double crack_depth_mm = 0.0;
  double delta_k_mpa_sqrtm = 0.0;
  double safety_factor = 10.0;
};

struct FatigueCreepConfig {
  FatigueCreepPreset preset = FatigueCreepPreset::GearToothFatigue;
  double cyclic_stress_mpa = 260.0;     // Alternating nominal stress amplitude sigma_a [MPa]
  double mean_stress_mpa = 85.0;        // Mean tensile stress sigma_m [MPa]
  double shear_stress_mpa = 90.0;       // Multiaxial torsional shear amplitude tau_a [MPa]
  double initial_crack_mm = 0.35;       // Initial surface micro-flaw depth a_0 [mm]
  double section_thick_mm = 22.0;       // Component critical cross-section thickness [mm]
  double temperature_k = 340.0;         // Service operating temperature [K]
  double corrosion_years = 10.0;        // Exposure duration in corrosive environment [years]
  double salinity_scale = 1.0;          // 0 = dry indoor, 1 = marine/road salt, 2.5 = aggressive brine
};

struct FatigueCreepSummary {
  double endurance_limit_mpa = 0.0;
  double fatemi_socie_param = 0.0;      // Critical-plane multiaxial fatigue damage parameter
  double initiation_cycles = 0.0;       // Basquin-Coffin-Manson crack initiation life N_i
  double propagation_cycles = 0.0;      // Paris-Erdogan da/dN integration life N_p until a >= a_c
  double total_life_cycles = 0.0;       // N_total = N_i + N_p
  double critical_crack_mm = 0.0;       // Fracture-toughness critical crack size a_c [mm]
  double final_crack_mm = 0.0;          // Crack depth at end of simulated exposure
  double initial_delta_k = 0.0;         // Initial stress intensity range [MPa*sqrt(m)]
  double creep_strain_rate_1_s = 0.0;   // Norton-Bailey secondary creep rate [1/s]
  double larson_miller_hours = 0.0;     // Creep rupture life [hours]
  double corrosion_loss_mm = 0.0;       // Uniform + maximum pit depth loss [mm]
  double degraded_sf = 10.0;            // Remaining Safety Factor after corrosion + crack growth
  bool fracture_predicted = false;
  bool scc_active = false;              // Stress Corrosion Cracking K_max > K_Iscc
};

[[nodiscard]] FatigueCreepPreset parseFatigueCreepPreset(std::string_view name) noexcept;

/// Multiaxial Fatigue (Basquin-Coffin-Manson + Fatemi-Socie), Paris-Erdogan Fracture Mechanics
/// Crack Growth (`da/dN = C * dK^m`), Norton-Bailey / Larson-Miller High-Temperature Creep,
/// and Faraday Pitting Corrosion / SCC Life Predictor.
class FatigueCreepCorrosionSolver {
 public:
  explicit FatigueCreepCorrosionSolver(const MaterialSpec& mat, const FatigueCreepConfig& cfg = {});

  [[nodiscard]] FatigueCreepSummary evaluate();

  [[nodiscard]] const FatigueCreepConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const MaterialSpec& material() const noexcept { return mat_; }
  [[nodiscard]] const std::vector<CrackGrowthPoint>& curve() const noexcept { return curve_; }
  [[nodiscard]] const FatigueCreepSummary& lastSummary() const noexcept { return summary_; }

 private:
  MaterialSpec mat_;
  FatigueCreepConfig cfg_;
  std::vector<CrackGrowthPoint> curve_;
  FatigueCreepSummary summary_{};
};

}  // namespace ms
