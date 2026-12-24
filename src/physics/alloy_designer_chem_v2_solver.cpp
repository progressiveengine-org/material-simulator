// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/alloy_designer_chem_v2_solver.h"

#include <algorithm>
#include <cmath>

namespace ms {

namespace {
double clampVal(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));
}
}  // namespace

AlloyChemV2Mode parseAlloyChemV2Mode(std::string_view name) noexcept {
  if (name == "hydrogen_embrittlement" || name == "hydrogen") return AlloyChemV2Mode::HydrogenEmbrittlement;
  if (name == "concrete_hydration" || name == "hydration") return AlloyChemV2Mode::ConcreteHydrationCure;
  return AlloyChemV2Mode::AlloyDesignerCalphad;
}

AlloyDesignerChemV2Solver::AlloyDesignerChemV2Solver(const AlloyChemV2Config& cfg) : cfg_(cfg) {
  (void)evaluate();
}

void AlloyDesignerChemV2Solver::configure(const AlloyChemV2Config& cfg) {
  cfg_ = cfg;
  (void)evaluate();
}

AlloyChemV2Summary AlloyDesignerChemV2Solver::evaluate() {
  cells_.clear();
  summary_ = {};

  const double c_wt = clampVal(cfg_.carbon_wt_pct, 0.05, 1.15);
  const double alloy_wt = clampVal(cfg_.cr_ni_wt_pct, 0.0, 14.0);
  const double rate = clampVal(cfg_.cooling_rate_k_s, 0.5, 450.0);

  // Andrews empirical M_s [C] + hardenability critical cooling rate v_crit [K/s]
  const double ms_c = clampVal(539.0 - 423.0 * c_wt - 12.1 * (alloy_wt * 0.55) - 17.7 * (alloy_wt * 0.45), 95.0, 495.0);
  const double v_crit = clampVal(120.0 * std::exp(-0.55 * alloy_wt - 1.4 * c_wt), 3.0, 180.0);
  const double f_mart = clampVal(1.0 - std::exp(-1.8 * (rate / std::max(1.0, v_crit))), 0.0, 0.96);
  const double f_bain = clampVal((1.0 - f_mart) * (1.0 - std::exp(-0.6 * (rate / std::max(1.0, v_crit * 0.35)))), 0.0, 1.0 - f_mart);
  const double f_pear = std::max(0.0, 1.0 - f_mart - f_bain);

  const double hrc_mart = clampVal(25.0 + 62.0 * std::sqrt(c_wt), 32.0, 66.0);
  const double hrc = f_mart * hrc_mart + f_bain * (hrc_mart * 0.74) + f_pear * (16.0 + 18.0 * c_wt);
  const double yield_mpa = clampVal(240.0 + 24.5 * hrc + 35.0 * alloy_wt * 0.3, 260.0, 1950.0);
  const double kic_clean = clampVal(145.0 - 1.45 * hrc + 3.2 * alloy_wt, 28.0, 165.0);

  summary_.ms_temp_c = ms_c;
  summary_.martensite_pct = f_mart * 100.0;
  summary_.bainite_pct = f_bain * 100.0;
  summary_.pearlite_pct = f_pear * 100.0;
  summary_.hardness_hrc = hrc;
  summary_.yield_mpa = yield_mpa;
  summary_.fracture_kic_mpa_rtm = kic_clean;

  // Hydrogen Embrittlement (Fickian stress-assisted accumulation + HEDE decohesion)
  const double h_ppm = clampVal(rate * 0.04, 0.0, 14.0);
  const double h_factor = std::exp(-0.14 * h_ppm * (yield_mpa / 950.0));
  summary_.h_conc_ppm = h_ppm;
  summary_.kic_degraded_mpa_rtm = kic_clean * clampVal(h_factor, 0.18, 1.0);
  summary_.embrittlement_pct = (1.0 - clampVal(h_factor, 0.18, 1.0)) * 100.0;

  // Massive Concrete Pour Exothermic Portland Cement Hydration (Q_inf = 320 kJ/kg cement -> core-surface dT > 20 C cracks!)
  const double pour_thick_m = clampVal(rate * 0.015, 0.25, 3.5);
  const double alpha_hyd = clampVal(1.0 - std::exp(-0.95 * (1.0 + alloy_wt * 0.15)), 0.35, 0.94);
  const double dT_core = clampVal(48.0 * alpha_hyd * (pour_thick_m / (pour_thick_m + 0.55)), 6.0, 58.0);
  const double core_t = 20.0 + dT_core;
  const double surf_dt = dT_core * 0.62;
  summary_.core_temp_c = core_t;
  summary_.thermal_delta_t_c = surf_dt;
  summary_.hydration_degree_pct = alpha_hyd * 100.0;
  summary_.thermal_crack_risk = (surf_dt > 20.0);  // Classic Eurocode 2 / ACI 207 mass-concrete delta-T > 20 C threshold!

  // Populate 4x4x4 = 64 3D microstructure / hydration / crack-tip cells
  for (int iz = 0; iz < 4; ++iz) {
    for (int iy = 0; iy < 4; ++iy) {
      for (int ix = 0; ix < 4; ++ix) {
        const double x = (static_cast<double>(ix) - 1.5) * 0.055;
        const double y = (static_cast<double>(iy) - 1.5) * 0.055;
        const double z = (static_cast<double>(iz) - 1.5) * 0.055;
        const double r = std::sqrt(x * x + y * y + z * z) / 0.15;
        int pid = 0;
        double val = hrc;
        if (cfg_.mode == AlloyChemV2Mode::AlloyDesignerCalphad) {
          // Outer rim cools faster -> Martensite (2), intermediate -> Bainite (1), core -> Pearlite (0)
          const double local_m = clampVal(f_mart + 0.18 * (r - 0.5), 0.0, 1.0);
          pid = (local_m > 0.55) ? 2 : (f_bain > 0.25 ? 1 : 0);
          val = hrc * (0.85 + 0.25 * local_m);
        } else if (cfg_.mode == AlloyChemV2Mode::HydrogenEmbrittlement) {
          pid = (r < 0.55 && h_ppm > 1.5) ? 3 : 2;
          val = h_ppm * (1.5 - 0.6 * r);
        } else {
          pid = (r < 0.55) ? 3 : 0;
          val = core_t - surf_dt * clampVal(r, 0.0, 1.0);
        }
        cells_.push_back({x, y, z, 0.048, 0.048, 0.048, pid, val});
      }
    }
  }
  return summary_;
}

MaterialSpec AlloyDesignerChemV2Solver::exportCustomMaterialSpec() const {
  MaterialSpec m{};
  m.id = "custom_calphad_alloy";
  m.display_name = "Custom CALPHAD Designed Steel";
  m.material_class = MaterialClass::MetalAlloy;
  m.density_kg_m3 = 7840.0;
  m.youngs_modulus_pa = 208.0e9;
  m.poissons_ratio = 0.29;
  m.yield_strength_pa = summary_.yield_mpa * 1.0e6;
  m.ultimate_tensile_pa = summary_.yield_mpa * 1.24e6;
  m.compressive_strength_pa = summary_.yield_mpa * 1.30e6;
  m.fracture_energy_j_m2 = std::max(500.0, (summary_.fracture_kic_mpa_rtm * summary_.fracture_kic_mpa_rtm * 1.0e12) / 208.0e9);
  m.melting_or_decomp_k = 1765.0;
  m.thermal_conductivity_w_mk = 38.0;
  m.specific_heat_j_kgk = 475.0;
  m.thermal_expansion_1_k = 11.8e-6;
  m.electrical_conductivity_s_m = 4.2e6;
  m.relative_permeability = 140.0;
  m.relative_permittivity = 1.0;
  m.provenance_ref = "CALPHAD-CCT-Custom";
  return m;
}

}  // namespace ms
