// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <string>
#include <vector>

namespace ms {

struct ParetoDesignCandidate {
  std::string material_id;
  double vol_fraction = 0.5;
  double mass_kg = 1.0;
  double safety_factor = 2.0;
  double cost_usd = 10.0;
  double mass_saving_pct = 0.0;
  bool pareto_optimal = false;
  bool meets_constraints = false;
};

struct GenerativeDesignRequest {
  double design_load_kn = 45.0;
  double min_safety_factor = 2.0;
  double max_budget_usd = 85.0;
};

struct GenerativeDesignResult {
  int evaluated_designs = 0;
  int pareto_count = 0;
  std::string best_material_id;
  double best_mass_kg = 0.0;
  double best_mass_saving_pct = 0.0;
  double best_sf = 0.0;
  double best_cost_usd = 0.0;
  double best_vol_fraction = 0.42;
  std::vector<ParetoDesignCandidate> candidates;
};

/// Generative Inverse Engineering Optimizer: explores Material x SIMP Topology Pareto Front!
class GenerativeDesignOptimizer {
 public:
  [[nodiscard]] static GenerativeDesignResult optimize(const GenerativeDesignRequest& req);
  [[nodiscard]] static std::string formatParetoJson(const GenerativeDesignResult& res);
};

}  // namespace ms
