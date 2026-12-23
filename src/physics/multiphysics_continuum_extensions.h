// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <array>
#include <cstddef>
#include <vector>

#include "core/invariants.h"
#include "materials/material_spec.h"

namespace ms {

// ============================================================================
// 1. Orthotropic Timber / Wood Mechanics (Eurocode 5 / FPL Wood Handbook)
// ============================================================================

struct OrthotropicTimberSpec {
  double density_kg_m3 = 420.0;        // Scots Pine C24 dry-to-12% density [kg/m^3]
  double e_longitudinal_pa = 11.0e9;   // Along-grain Young's modulus E_L at 12% MC [Pa]
  double e_transverse_pa = 0.37e9;     // Across-grain Young's modulus E_T at 12% MC [Pa]
  double g_lt_pa = 0.69e9;             // Longitudinal-transverse shear modulus G_LT [Pa]
  double nu_lt = 0.42;                 // Major Poisson's ratio nu_LT [-]
  double bending_strength_l_pa = 24.0e6;   // Characteristic parallel bending f_m,k [Pa]
  double tensile_strength_t_pa = 0.50e6;   // Perpendicular-to-grain tension f_t,90 [Pa]
  double shear_strength_lt_pa = 4.0e6;     // Shear strength parallel to grain f_v,k [Pa]
  double moisture_content_pct = 12.0;      // Wood moisture content [%] (FSP ~ 28%)
  double grain_angle_deg = 0.0;            // Fiber orientation relative to beam axis [deg]
};

struct OrthotropicStressResult {
  double effective_e_x_pa = 0.0;       // Apparent stiffness along X for current grain & moisture [Pa]
  double effective_g_lt_pa = 0.0;      // Moisture-adjusted shear modulus [Pa]
  double sigma_xx_pa = 0.0;
  double sigma_yy_pa = 0.0;
  double tau_xy_pa = 0.0;
  double tsai_wu_failure_index = 0.0;  // >= 1.0 predicts fiber/matrix/splitting failure
};

struct TimberBeamResult {
  double effective_e_pa = 0.0;
  double max_deflection_m = 0.0;       // Simply-supported bending + orthotropic shear deflection [m]
  double max_bending_stress_pa = 0.0;
  double max_shear_stress_pa = 0.0;
  double safety_factor = 0.0;
  bool failure_predicted = false;
};

/// Evaluates rotated 2D plane-stress orthotropic timber stress & Tsai-Wu failure index
/// accounting for wood moisture content softening (FPL Wood Handbook).
[[nodiscard]] OrthotropicStressResult evaluateOrthotropicTimberStress2D(
    const OrthotropicTimberSpec& spec,
    double eps_xx,
    double eps_yy,
    double gamma_xy) noexcept;

/// Evaluates a simply-supported orthotropic timber beam / log-cabin joist / wooden bed rail
/// under uniform line load `distributed_load_n_m` [N/m] + self-weight.
[[nodiscard]] TimberBeamResult evaluateOrthotropicTimberBeam(
    const OrthotropicTimberSpec& spec,
    double span_m,
    double width_m,
    double height_m,
    double distributed_load_n_m) noexcept;

// ============================================================================
// 2. Hyperelastic Neo-Hookean + Ogden-Roxburgh Mullins Elastomer (Rubber/Tires)
// ============================================================================

struct HyperelasticRubberSpec {
  double mu_pa = 1.5e6;          // Initial shear modulus mu_0 (carbon-black tire rubber) [Pa]
  double bulk_k_pa = 2.0e9;      // Nearly incompressible bulk modulus K [Pa]
  double mullins_r = 2.8;        // Ogden-Roxburgh softening limit parameter r > 1 [-]
  double mullins_m_pa = 0.35e6;  // Softening scale parameter m [Pa]
  double mullins_beta = 0.10;    // Dimensionless saturation parameter beta [-]
};

struct RubberUniaxialState {
  double stretch_lambda = 1.0;       // Axial stretch ratio L / L_0 [-]
  double strain_energy_j_m3 = 0.0;   // Virgin Neo-Hookean strain energy W [J/m^3]
  double mullins_eta = 1.0;          // Damage/softening factor eta in (0, 1]
  double engineering_stress_pa = 0.0;// First Piola-Kirchhoff nominal stress P_11 [Pa]
  double true_stress_pa = 0.0;       // Cauchy true stress sigma_11 = lambda * P_11 [Pa]
};

/// Evaluates uniaxial incompressible Neo-Hookean stress with Ogden-Roxburgh (1999)
/// cyclic Mullins stress softening given current stretch `lambda` and historical peak
/// strain energy `w_max_j_m3` (updated in-place when `W > w_max_j_m3`).
[[nodiscard]] RubberUniaxialState evaluateMullinsRubberUniaxial(
    const HyperelasticRubberSpec& spec,
    double stretch_lambda,
    double& w_max_j_m3) noexcept;

/// Evaluates full 2D compressible Neo-Hookean First Piola-Kirchhoff stress tensor
/// P = eta * (mu * (F - F^{-T}) + lambda * ln(J) * F^{-T}) (row-major 2x2).
[[nodiscard]] std::array<double, 4> evaluateNeoHookeanPiola2D(
    const std::array<double, 4>& F,
    double mu_pa,
    double lambda_pa,
    double mullins_eta = 1.0) noexcept;

// ============================================================================
// 3. Coupled 2D Fourier Heat Conduction + Laser / Soldering Thermal Stress
// ============================================================================

struct Thermomechanical2DConfig {
  double width_m = 0.06;               // Plate width [m]
  double height_m = 0.04;              // Plate height [m]
  double thickness_m = 0.002;          // Plate thickness [m]
  int nx = 30;                         // Thermal grid columns
  int ny = 20;                         // Thermal grid rows
  double ambient_temp_k = PhysicalInvariants::kDefaultAmbientK;
  double melt_temp_k = 1793.15;        // Melting temperature (steel ~1793 K; SAC305 ~490.15 K)
  double thermal_expansion_1_k = 12.0e-6;  // Linear CTE alpha [1/K]
  double convection_h_w_m2k = 25.0;    // Natural/forced air convection [W/(m^2*K)]
  double surface_emissivity = 0.35;    // Surface thermal radiation emissivity [-]

  // Focused Beer-Lambert laser beam or soldering iron tip heat source
  double source_power_w = 450.0;       // Laser power [W] (or ~45-65 W soldering iron)
  double source_absorptivity = 0.45;   // Absorbed power fraction [-]
  double spot_radius_m = 0.0025;       // Gaussian 1/e^2 spot radius [m]
  double beam_x_m = 0.015;             // Initial beam center X [m]
  double beam_y_m = 0.020;             // Initial beam center Y [m]
  double scan_speed_x_m_s = 0.025;     // Travel speed along +X [m/s]
  SimulationMode mode = SimulationMode::RealTime;
};

struct ThermomechanicalSummary2D {
  double time_s = 0.0;
  int substeps_executed = 0;
  double beam_x_m = 0.0;
  double beam_y_m = 0.0;
  double peak_temp_k = 0.0;
  double mean_temp_k = 0.0;
  double peak_thermal_stress_mpa = 0.0;
  std::size_t melted_cells = 0;
  bool melt_pool_active = false;
  bool pcb_delamination_risk = false;  // True when peak T >= 413.15 K (FR-4 T_g)
};

/// Dual-mode 2D transient Fourier heat conduction + Beer-Lambert laser / soldering
/// iron heat source + constrained biaxial thermal stress solver.
class CoupledThermomechanical2DSolver {
 public:
  CoupledThermomechanical2DSolver(const MaterialSpec& mat, const Thermomechanical2DConfig& cfg);

  /// Moves the laser / soldering iron center to `(x_m, y_m)` interactively.
  void setBeamPosition(double x_m, double y_m) noexcept;

  /// Advances coupled transient heat conduction and thermal stress by `dt_s` seconds.
  ThermomechanicalSummary2D step(double dt_s);

  [[nodiscard]] const Thermomechanical2DConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<double>& temperaturesK() const noexcept { return temp_k_; }
  [[nodiscard]] const std::vector<double>& thermalStressMpa() const noexcept { return stress_mpa_; }

 private:
  [[nodiscard]] double computeStableSubstepDt() const noexcept;
  [[nodiscard]] ThermomechanicalSummary2D summarize(int substeps) const noexcept;

  MaterialSpec mat_;
  Thermomechanical2DConfig cfg_;
  double dx_m_ = 0.002;
  double dy_m_ = 0.002;
  double time_s_ = 0.0;
  std::vector<double> temp_k_;
  std::vector<double> temp_next_k_;
  std::vector<double> stress_mpa_;
};

}  // namespace ms
