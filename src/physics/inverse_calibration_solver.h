// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class InverseFitTask : std::uint8_t {
  JohnsonCookTensileFit = 0,    // Nelder-Mead recovery of (A, B, n) from Hopkinson / tensile lab data
  HighSpeedBallisticVideoFit = 1,// Inverse calibration of RHA/Ceramic armor strength from high-speed video data
  OgdenElastomerFit = 2,        // Inverse hyperelastic Ogden (mu_1, alpha_1) fit to uniaxial stretch curve
};

struct ObservedCurvePoint {
  double x = 0.0;        // Strain / Impact Velocity / Stretch lambda
  double y_obs = 0.0;    // Observed Stress [MPa] / Residual Velocity [m/s]
  double y_fit = 0.0;    // Fitted constitutive prediction
};

struct InverseCalibrationConfig {
  InverseFitTask task = InverseFitTask::JohnsonCookTensileFit;
  double measurement_noise_pct = 2.0;  // Realistic sensor / high-speed camera digitization noise [%]
  int max_simplex_iters = 160;
};

struct InverseCalibrationSummary {
  int iterations = 0;
  double param_1 = 0.0;        // A [MPa] / Armor Strength Y_t [MPa] / Ogden mu_1 [MPa]
  double param_2 = 0.0;        // B [MPa] / Spall Cone Factor / Ogden alpha_1
  double param_3 = 0.0;        // n [-] / Ceramic Dwell Factor / Incompressibility factor
  double rmse = 0.0;
  double r_squared = 0.0;
  double ci95_pct = 0.0;       // Estimated 95% parameter confidence interval [%]
  bool converged = false;
  std::string param_labels;
};

[[nodiscard]] InverseFitTask parseInverseFitTask(std::string_view name) noexcept;

/// Nonlinear Inverse Material Parameter Identification Engine (Nelder-Mead Simplex Optimizer):
///   - Calibrates Johnson-Cook plasticity, High-Speed Ballistic Video armor models, and
///     Ogden hyperelastic elastomers directly against experimental / video-digitized curves.
class InverseCalibrationSolver {
 public:
  explicit InverseCalibrationSolver(const InverseCalibrationConfig& cfg = {});

  [[nodiscard]] InverseCalibrationSummary fit();

  [[nodiscard]] const InverseCalibrationConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<ObservedCurvePoint>& curve() const noexcept { return curve_; }
  [[nodiscard]] const InverseCalibrationSummary& lastSummary() const noexcept { return summary_; }

 private:
  InverseCalibrationConfig cfg_;
  std::vector<ObservedCurvePoint> curve_;
  InverseCalibrationSummary summary_{};
};

}  // namespace ms
