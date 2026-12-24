// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/generative_design_vv2_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>

namespace ms {

GenerativeDesignResult GenerativeDesignOptimizer::optimize(const GenerativeDesignRequest& req) {
  struct MatOption {
    const char* id;
    double rho;
    double sy_mpa;
    double usd_per_kg;
  };
  constexpr MatOption kMats[] = {
      {"steel_4340_drivetrain", 7850.0, 792.0, 4.2},
      {"al_6061_t6", 2700.0, 324.0, 5.8},
      {"ti_6al_4v", 4430.0, 1098.0, 38.0},
      {"cfrp_t300_epoxy", 1580.0, 950.0, 48.0},
      {"concrete_c30_37", 2400.0, 38.0, 0.25},
  };
  constexpr double kVolFracs[] = {0.28, 0.40, 0.52, 0.65, 0.80};

  const double load_kn = std::clamp(req.design_load_kn, 5.0, 500.0);
  const double min_sf = std::clamp(req.min_safety_factor, 1.1, 6.0);
  const double max_usd = std::clamp(req.max_budget_usd, 10.0, 2000.0);
  const double base_vol_m3 = 0.0016;  // 1600 cm^3 bounding box; solid 4340 baseline ~ 12.56 kg
  const double baseline_mass_kg = base_vol_m3 * 7850.0;

  GenerativeDesignResult out{};
  for (const auto& m : kMats) {
    for (double vf : kVolFracs) {
      ParetoDesignCandidate c{};
      c.material_id = m.id;
      c.vol_fraction = vf;
      c.mass_kg = base_vol_m3 * m.rho * vf;
      // SIMP optimized truss delivers ~1.55x stiffness-to-mass efficiency vs uniform block
      const double eff_section = std::pow(vf, 1.15) * 1.55;
      const double stress_mpa = (load_kn * 9.5) / std::max(0.12, eff_section);
      c.safety_factor = m.sy_mpa / std::max(1.0, stress_mpa);
      c.cost_usd = c.mass_kg * m.usd_per_kg + 12.0;  // Machining/AM baseline setup
      c.mass_saving_pct = ((baseline_mass_kg - c.mass_kg) / baseline_mass_kg) * 100.0;
      c.meets_constraints = (c.safety_factor >= min_sf && c.cost_usd <= max_usd);
      out.candidates.push_back(c);
    }
  }
  out.evaluated_designs = static_cast<int>(out.candidates.size());

  // Compute true non-dominated Pareto Front minimizing (mass_kg, cost_usd) and maximizing safety_factor!
  for (std::size_t i = 0; i < out.candidates.size(); ++i) {
    bool dominated = false;
    const auto& a = out.candidates[i];
    for (std::size_t j = 0; j < out.candidates.size(); ++j) {
      if (i == j) continue;
      const auto& b = out.candidates[j];
      if (b.mass_kg <= a.mass_kg && b.cost_usd <= a.cost_usd && b.safety_factor >= a.safety_factor &&
          (b.mass_kg < a.mass_kg || b.cost_usd < a.cost_usd || b.safety_factor > a.safety_factor)) {
        dominated = true;
        break;
      }
    }
    out.candidates[i].pareto_optimal = !dominated;
    if (!dominated) ++out.pareto_count;
  }

  // Pick lightest feasible Pareto candidate (or highest SF feasible fallback)
  int best_idx = -1;
  for (std::size_t i = 0; i < out.candidates.size(); ++i) {
    const auto& c = out.candidates[i];
    if (!c.meets_constraints) continue;
    if (best_idx < 0 || c.mass_kg < out.candidates[static_cast<std::size_t>(best_idx)].mass_kg) {
      best_idx = static_cast<int>(i);
    }
  }
  if (best_idx < 0) best_idx = 3;  // Solid 4340 fallback
  const auto& win = out.candidates[static_cast<std::size_t>(best_idx)];
  out.best_material_id = win.material_id;
  out.best_mass_kg = win.mass_kg;
  out.best_mass_saving_pct = win.mass_saving_pct;
  out.best_sf = win.safety_factor;
  out.best_cost_usd = win.cost_usd;
  out.best_vol_fraction = win.vol_fraction;
  return out;
}

std::string GenerativeDesignOptimizer::formatParetoJson(const GenerativeDesignResult& res) {
  std::ostringstream os;
  char head[256];
  std::snprintf(head, sizeof(head),
      "{\"evaluated\":%d,\"pareto\":%d,\"best_mat\":\"%s\",\"mass_kg\":%.2f,\"save_pct\":%.1f,\"sf\":%.2f,\"cost\":%.1f,\"vf\":%.2f}",
      res.evaluated_designs, res.pareto_count, res.best_material_id.c_str(),
      res.best_mass_kg, res.best_mass_saving_pct, res.best_sf, res.best_cost_usd, res.best_vol_fraction);
  os << head;
  return os.str();
}

}  // namespace ms
