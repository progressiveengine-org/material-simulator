// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "core/invariants.h"
#include "materials/material_spec.h"

namespace ms {

/// Configuration for the Unified 4-Way Coupled Multiphysics Kernel
/// (Electromagnetic Joule Heat <-> Transient Thermal Conduction <-> Thermo-Elasto-Plastic Stress <-> Damage Fracture).
struct UnifiedMultiphysicsConfig {
  int nx = 24;
  int ny = 14;
  double length_m = 0.12;
  double height_m = 0.05;
  double em_power_w = 1800.0;           // Electromagnetic / laser / induction volumetric power [W]
  double mechanical_load_mpa = 240.0;   // Applied axial/bending mechanical stress [MPa]
  double total_time_s = 0.45;           // Total coupled integration horizon [s]
  SimulationMode mode = SimulationMode::RealTime;
};

struct UnifiedMultiphysicsState {
  double time_s = 0.0;
  double peak_temp_k = PhysicalInvariants::kDefaultAmbientK;
  double max_von_mises_mpa = 0.0;
  double max_damage = 0.0;
  double max_displacement_mm = 0.0;
  double degraded_stiffness_pct = 100.0;
  double total_em_energy_j = 0.0;
  std::size_t fractured_cells = 0;
  int coupled_steps = 0;
};

/// Operator-split 4-Way Coupled Multiphysics Orchestrator:
///   1) Electromagnetic Joule heating Q_EM(x, y, t) modulated by local conductivity sigma(T, D)
///   2) Transient 2D Fourier heat conduction with damage-degraded k_eff = (1 - D)^2 * k
///   3) Coupled thermal-expansion + mechanical stress with Johnson-Cook thermal yield softening sigma_y(T)
///   4) Irreversible continuum fracture damage D in [0, 1] feeding back into both E_eff and k_eff!
class UnifiedMultiphysicsKernel {
 public:
  UnifiedMultiphysicsKernel(const MaterialSpec& mat, const UnifiedMultiphysicsConfig& cfg = {});

  void reset();
  UnifiedMultiphysicsState step(double dt_s);
  UnifiedMultiphysicsState runToHorizon();

  /// Packs `[temp_k, stress_mpa, damage]` (3 floats/cell) for live visualization & ParaView export.
  [[nodiscard]] std::size_t packCoupledField(float* out_buf, std::size_t max_cells) const noexcept;

  [[nodiscard]] const UnifiedMultiphysicsConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const UnifiedMultiphysicsState& state() const noexcept { return state_; }
  [[nodiscard]] int nx() const noexcept { return cfg_.nx; }
  [[nodiscard]] int ny() const noexcept { return cfg_.ny; }

 private:
  MaterialSpec mat_;
  UnifiedMultiphysicsConfig cfg_;
  double dx_ = 0.005;
  double dy_ = 0.0035;
  std::vector<double> temp_k_;
  std::vector<double> temp_next_k_;
  std::vector<double> stress_mpa_;
  std::vector<double> damage_;
  UnifiedMultiphysicsState state_{};
};

/// A-Posteriori Real-Time vs High-Precision Convergence & Error Estimator
/// using spatial 2x + temporal 4x refinement and Richardson extrapolation bounds.
struct FidelityErrorReport {
  UnifiedMultiphysicsState realtime_state{};
  UnifiedMultiphysicsState precision_state{};
  double temp_rel_error_pct = 0.0;
  double stress_rel_error_pct = 0.0;
  double damage_abs_error = 0.0;
  double max_combined_error_pct = 0.0;
  double richardson_extrapolated_temp_k = 0.0;
  std::string confidence_tier = "VERIFIED";  // "VERIFIED (<3%)", "ACCEPTABLE (<10%)", "REFINE (>=10%)"
};

[[nodiscard]] FidelityErrorReport evaluateMultiphysicsErrorBounds(
    const MaterialSpec& mat,
    const UnifiedMultiphysicsConfig& base_cfg);

}  // namespace ms
