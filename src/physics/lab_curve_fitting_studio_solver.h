// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class FittingConstitutiveModel : std::uint8_t {
  JohnsonCookPlastic = 0,     // sigma = A + B * eps^n
  OgdenHyperelastic = 1,      // sigma = mu * (lam^(a-1) - lam^(-0.5*a - 1))
  HgoBioTissue = 2,           // sigma = 2*c10*(lam - lam^-2) + k1*(lam^2 - 1)*exp(k2*(lam^2 - 1)^2)
  PronyViscoelastic = 3,      // G(t) = G_inf + G_1 * exp(-t / tau_1)
  JohnsonHolmquistJh2 = 4,    // sigma_i* = A * (P* + T*)^N
};

struct LabDataPoint {
  double x = 0.0;
  double y_exp = 0.0;
  double y_model = 0.0;
};

struct LabCurveFittingConfig {
  FittingConstitutiveModel model = FittingConstitutiveModel::JohnsonCookPlastic;
  std::string material_label = "Custom_Lab_Alloy";
  double noise_pct = 1.5;
  int max_lm_iters = 60;
};

struct LabCurveFittingResult {
  std::string model_name;
  std::array<std::string, 3> param_names{"A", "B", "n"};
  std::array<double, 3> params{0.0, 0.0, 0.0};
  int data_points = 0;
  int lm_iterations = 0;
  double rmse = 0.0;
  double r_squared = 0.0;
  double ci95_pct = 0.0;
  bool converged = false;
  std::string status = "CONVERGED";
};

[[nodiscard]] FittingConstitutiveModel parseFittingModel(std::string_view name) noexcept;

/// Interactive Experimental Material Curve Fitting Engine (C++26 Damped Levenberg-Marquardt):
/// Parses real laboratory CSV stress-strain / DMA / SHPB / ceramic curves, recovers constitutive
/// parameters via damped Gauss-Newton / Levenberg-Marquardt, and exports LS-DYNA (.k) & Abaqus (.inp) cards.
class LabCurveFittingStudioSolver {
 public:
  explicit LabCurveFittingStudioSolver(const LabCurveFittingConfig& cfg = {});

  int loadExperimentalCsv(std::string_view csv_text);
  [[nodiscard]] LabCurveFittingResult fitLevenbergMarquardt();

  [[nodiscard]] std::string exportLsDynaCard() const;
  [[nodiscard]] std::string exportAbaqusCard() const;
  [[nodiscard]] std::string exportMaterialJson() const;
  [[nodiscard]] std::string statusJson() const;

  [[nodiscard]] const LabCurveFittingConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<LabDataPoint>& points() const noexcept { return pts_; }
  [[nodiscard]] const LabCurveFittingResult& result() const noexcept { return res_; }

 private:
  void generateBuiltinLabDataset();
  [[nodiscard]] double evalModel(double x, const std::array<double, 3>& p) const noexcept;

  LabCurveFittingConfig cfg_{};
  std::vector<LabDataPoint> pts_;
  LabCurveFittingResult res_{};
};

}  // namespace ms
