// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstddef>
#include <vector>

namespace ms {

// ============================================================================
// 1. 2D TMz Maxwell FDTD Yee-Grid Solver (Wave Propagation, Eddy Currents & Shielding)
// ============================================================================

struct MaxwellFdtd2DConfig {
  int nx = 64;
  int ny = 48;
  double dx_m = 0.002;           // Spatial cell pitch [m] (2 mm -> resolves up to ~15 GHz)
  double source_freq_hz = 6.0e9; // Dipole excitation frequency [Hz]
  double source_amp_v_m = 100.0; // Source electric field amplitude [V/m]
  int source_ix = 14;
  int source_iy = 24;
};

struct MaxwellFdtd2DSummary {
  double time_ns = 0.0;
  int steps_executed = 0;
  double peak_ez_v_m = 0.0;
  double total_em_energy_j_m = 0.0;      // Electromagnetic energy per unit depth [J/m]
  double cumulative_joule_heat_j_m = 0.0;// Integrated eddy-current sigma*E_z^2 heat [J/m]
  double probe_before_rms_v_m = 0.0;     // RMS |E_z| ahead of slab
  double probe_behind_rms_v_m = 0.0;     // RMS |E_z| behind slab
  double shielding_db = 0.0;             // 20*log10(E_before / E_behind) [dB]
};

/// 2D TMz leapfrog Yee-grid Maxwell FDTD solver with spatially varying permittivity
/// `eps_r`, conductivity `sigma` (eddy currents & Joule heating), and Mur 1st-order ABC.
class MaxwellFdtd2DSolver {
 public:
  explicit MaxwellFdtd2DSolver(const MaxwellFdtd2DConfig& cfg = {});

  /// Inserts a rectangular dielectric or conductive metallic slab (eddy-current shield
  /// or induction-heating workpiece) over cell range `[ix0, ix1) x [iy0, iy1)`.
  void addMaterialSlab(int ix0, int ix1, int iy0, int iy1, double eps_r, double sigma_s_m);

  /// Advances FDTD Yee fields `(H_x, H_y, E_z)` for `num_steps` CFL-stable leapfrog ticks.
  MaxwellFdtd2DSummary runSteps(int num_steps, int probe_before_ix = 22, int probe_behind_ix = 46);

  [[nodiscard]] const MaxwellFdtd2DConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<double>& ezField() const noexcept { return ez_; }
  [[nodiscard]] const std::vector<double>& jouleDensity() const noexcept { return joule_w_m3_; }
  [[nodiscard]] double dtS() const noexcept { return dt_s_; }

 private:
  MaxwellFdtd2DConfig cfg_;
  double dt_s_ = 0.0;
  double time_s_ = 0.0;
  int step_count_ = 0;
  double cumulative_joule_j_m_ = 0.0;

  std::vector<double> ez_;
  std::vector<double> hx_;
  std::vector<double> hy_;
  std::vector<double> eps_r_;
  std::vector<double> sigma_;
  std::vector<double> joule_w_m3_;
  // Mur 1st-order ABC boundary history strips
  std::vector<double> ez_left_prev_;
  std::vector<double> ez_right_prev_;
  std::vector<double> ez_bot_prev_;
  std::vector<double> ez_top_prev_;
};

/// Classical electromagnetic skin depth delta = sqrt(2 / (omega * mu * sigma)) [m].
[[nodiscard]] double computeSkinDepthM(
    double freq_hz,
    double conductivity_s_m,
    double rel_permeability = 1.0) noexcept;

// ============================================================================
// 2. Jiles-Atherton Ferromagnetic Hysteresis Model (Electrical Steel & CRT Yokes)
// ============================================================================

struct JilesAthertonSpec {
  double m_sat_a_m = 1.60e6;  // Saturation magnetization M_s [A/m] (silicon steel)
  double a_domain_a_m = 1100.0;// Domain wall density shape parameter a [A/m]
  double alpha = 1.6e-3;      // Inter-domain Weiss coupling alpha [-]
  double k_pinning_a_m = 450.0;// Domain pinning / coercivity parameter k [A/m]
  double c_reversibility = 0.20;// Reversible wall bowing ratio c in [0, 1) [-]
};

struct BhLoopPoint {
  double h_a_m = 0.0;
  double b_tesla = 0.0;
};

struct JilesAthertonResult {
  double b_sat_tesla = 0.0;         // Peak flux density at +H_max [T]
  double remanence_br_tesla = 0.0;  // Residual flux density B(H=0) [T]
  double coercivity_hc_a_m = 0.0;   // Coercive field H(B=0) [A/m]
  double hysteresis_loss_j_m3 = 0.0;// Core loss per cycle integral H dB [J/m^3]
  std::vector<BhLoopPoint> loop;    // Sampled closed major B-H hysteresis loop
};

/// Integrates the Jiles-Atherton ferromagnetic hysteresis differential equation over a
/// complete major magnetization cycle (`0 -> +H_max -> -H_max -> +H_max`).
[[nodiscard]] JilesAthertonResult evaluateJilesAthertonLoop(
    const JilesAthertonSpec& spec,
    double h_max_a_m = 15000.0,
    int steps_per_half_cycle = 400);

}  // namespace ms
