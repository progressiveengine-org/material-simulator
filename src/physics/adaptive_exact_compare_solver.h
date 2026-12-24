// SPDX-License-Identifier: AGPL-3.0-only
// Material Simulator 7.0 — Track 9: True Realtime-vs-Exact h-Adaptive Mesh Refinement
// & Richardson Extrapolation Convergence Engine (target error < 0.5%)
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class ExactBenchmarkCase : std::uint8_t {
  NafemsLe1EllipticMembrane = 0,  // Classic NAFEMS LE1: sigma_yy = 92.7 MPa at point D
  NafemsLe10ThickPlate = 1,       // NAFEMS LE10: sigma_yy = -5.38 MPa at upper surface
  CantileverBeamStress = 2,       // Exact Timoshenko cantilever beam with shear correction
  ThermalSteadyWall = 3,          // Exact 1D/2D nonlinear k(T) thermal conduction
};

struct RefinementLevelRecord {
  int level = 0;
  int elements = 0;
  double mesh_h_mm = 40.0;
  double metric_value = 0.0;
  double rel_error_pct = 0.0;
  double compute_ms = 0.0;
};

struct AdaptiveCellError3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double realtime_val = 0.0;
  double exact_val = 0.0;
  double local_error_pct = 0.0;
};

struct AdaptiveExactConfig {
  ExactBenchmarkCase bench = ExactBenchmarkCase::NafemsLe1EllipticMembrane;
  double target_error_pct = 0.5;
  int max_levels = 4;
};

struct AdaptiveExactSummary {
  double realtime_value = 0.0;
  double exact_value = 0.0;
  double richardson_extrapolated = 0.0;
  double analytical_reference = 92.7;
  double realtime_error_pct = 0.0;
  double exact_error_pct = 0.0;
  double observed_order_p = 2.0;
  int final_elements = 0;
  int levels_used = 0;
  bool converged = false;
  std::string unit = "MPa";
  std::string status = "CONVERGED (< 0.5% ERROR)";
};

class AdaptiveExactCompareSolver {
 public:
  explicit AdaptiveExactCompareSolver(const AdaptiveExactConfig& cfg = {});

  AdaptiveExactSummary solve(const AdaptiveExactConfig& cfg);

  [[nodiscard]] const AdaptiveExactSummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::vector<RefinementLevelRecord>& history() const noexcept { return history_; }
  [[nodiscard]] const std::vector<AdaptiveCellError3D>& cells() const noexcept { return cells_; }
  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string engineeringReportMarkdown() const;

  /// Exact Richardson extrapolation from coarse (h) and fine (h/2) solutions of order p.
  [[nodiscard]] static double richardsonExtrapolate(double u_coarse, double u_fine, double order_p = 2.0) noexcept;

 private:
  AdaptiveExactConfig cfg_{};
  AdaptiveExactSummary summary_{};
  std::vector<RefinementLevelRecord> history_;
  std::vector<AdaptiveCellError3D> cells_;
};

[[nodiscard]] ExactBenchmarkCase parseExactBenchmarkCase(std::string_view name) noexcept;

}  // namespace ms
