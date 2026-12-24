// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/civil_building_asphalt_v3_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace ms {

namespace {
double clampVal(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));
}
}  // namespace

CivilAsphaltV3Preset parseCivilAsphaltV3Preset(std::string_view name) noexcept {
  if (name == "timber_cabin_opt" || name == "timber") return CivilAsphaltV3Preset::TimberCabinAutoSize;
  if (name == "cable_stayed_bridge" || name == "bridge") return CivilAsphaltV3Preset::CableStayedBridge;
  if (name == "asphalt_alligator_v2" || name == "asphalt") return CivilAsphaltV3Preset::AsphaltAlligatorV2;
  return CivilAsphaltV3Preset::BalconyRebarAutoSize;
}

CivilBuildingAsphaltV3Solver::CivilBuildingAsphaltV3Solver(const CivilAsphaltV3Config& cfg) : cfg_(cfg) {
  reset();
}

void CivilBuildingAsphaltV3Solver::configure(const CivilAsphaltV3Config& cfg) {
  cfg_ = cfg;
  reset();
}

void CivilBuildingAsphaltV3Solver::reset() {
  time_s_ = 0.0;
  evaluate();
}

void CivilBuildingAsphaltV3Solver::evaluate() {
  nodes_.clear();
  summary_ = {};
  summary_.sim_time_s = time_s_;
  const double tgt_sf = clampVal(cfg_.target_sf, 1.2, 4.0);

  if (cfg_.preset == CivilAsphaltV3Preset::BalconyRebarAutoSize) {
    // Eurocode 2 Reinforced Concrete Cantilever Balcony Slab (C30/37 + B500B steel):
    // M_ed = 0.5 * (1.35 * g_k + 1.5 * q_k) * L^2; auto-sizes slab thickness h [mm] & phi12 rebar spacing [mm]!
    const double L = clampVal(cfg_.span_or_axle_val, 0.8, 4.5);
    const double q_kpa = clampVal(cfg_.live_load_or_temp, 1.5, 25.0);
    double h_m = 0.14;
    double spacing_mm = 150.0;
    double sf = 1.0;
    double defl_mm = 0.0;
    for (int it = 0; it < 20; ++it) {
      const double g_kpa = 25.0 * h_m + 1.2;
      const double w_tot = g_kpa + q_kpa;
      const double m_knm = 0.5 * w_tot * L * L;  // per meter width
      const double d_eff = std::max(0.08, h_m - 0.035);
      // B500B phi12 rebar (As = 113 mm^2 per bar)
      const double as_mm2_m = 113.1 * (1000.0 / spacing_mm);
      const double m_rd_knm = (as_mm2_m * 1.0e-6) * 435.0e3 * (0.88 * d_eff);
      sf = m_rd_knm / std::max(0.1, m_knm);
      const double I_cr = 0.38 * (1.0 * h_m * h_m * h_m / 12.0);
      defl_mm = ((w_tot * 1000.0) * std::pow(L, 4.0) / (8.0 * 33.0e9 * I_cr)) * 1000.0;
      if (sf >= tgt_sf && defl_mm <= (L * 1000.0 / 250.0)) break;
      if (spacing_mm > 85.0) spacing_mm -= 15.0;
      else h_m += 0.02;
    }
    summary_.optimal_dim_mm = h_m * 1000.0;
    summary_.optimal_spacing_mm = spacing_mm;
    summary_.achieved_sf = sf;
    summary_.max_deflection_mm = defl_mm;
    summary_.estimated_mass_kg = L * 3.0 * h_m * 2450.0;
    summary_.code_compliant = (sf >= 1.5);
    char buf[128];
    std::snprintf(buf, sizeof(buf), "EC2 Optimal Slab: h=%.0f mm, B500B phi12 @ %.0f mm (SF=%.2f)",
                  summary_.optimal_dim_mm, spacing_mm, sf);
    summary_.design_recommendation = buf;

    // 3D cantilever slab + supporting wall + B500B top tension rebar bars
    nodes_.push_back({-0.35, 0.0, 0.0, 0.14, 0.55, 0.60, 4.5, 4.5, 0.0, 0, false});
    for (int i = 0; i < 8; ++i) {
      const double u = (static_cast<double>(i) + 0.5) / 8.0;
      const double drop = -0.06 * u * u * (defl_mm / 12.0);
      const double dmg = clampVal((1.2 - sf) * (1.0 - u), 0.0, 1.0);
      nodes_.push_back({-0.25 + u * 0.65, 0.05 + drop, 0.0, 0.078, std::max(0.04, h_m * 0.35), 0.56,
                        (1.0 - u) * 18.0 / std::max(0.4, sf), sf, dmg, 0, sf < 1.0});
    }
    for (int b = -2; b <= 2; ++b) {
      nodes_.push_back({0.05, 0.08, static_cast<double>(b) * 0.11, 0.68, 0.012, 0.012, 220.0 / std::max(0.5, sf), sf, 0.0, 1, false});
    }
  } else if (cfg_.preset == CivilAsphaltV3Preset::TimberCabinAutoSize) {
    // Eurocode 5 Scots Pine C24 Log Cabin (f_m,k = 24 MPa, E_0,mean = 11 GPa) under snow load!
    const double span_m = clampVal(cfg_.span_or_axle_val * 2.0, 2.5, 9.0);
    const double snow_kpa = clampVal(cfg_.live_load_or_temp, 0.8, 12.0);
    double log_d_mm = 180.0;
    double rafter_sp_mm = 800.0;
    double sf = 1.0, defl = 0.0;
    for (int it = 0; it < 18; ++it) {
      const double q_line = (snow_kpa + 0.65) * (rafter_sp_mm * 1.0e-3);  // kN/m
      const double M = q_line * span_m * span_m / 8.0;
      const double d_m = log_d_mm * 1.0e-3;
      const double W_el = 3.14159265 * d_m * d_m * d_m / 32.0;
      const double sigma_mpa = (M * 1000.0) / std::max(1.0e-7, W_el) * 1.0e-6;
      const double f_md = 24.0 * 0.8 / 1.3;  // k_mod=0.8 (snow), gamma_M=1.3 -> 14.77 MPa
      sf = f_md / std::max(0.1, sigma_mpa);
      const double I_sec = 3.14159265 * std::pow(d_m, 4.0) / 64.0;
      defl = (5.0 * (q_line * 1000.0) * std::pow(span_m, 4.0) / (384.0 * 11.0e9 * I_sec)) * 1000.0;
      if (sf >= tgt_sf && defl <= span_m * 1000.0 / 300.0) break;
      if (rafter_sp_mm > 450.0) rafter_sp_mm -= 70.0;
      else log_d_mm += 20.0;
    }
    summary_.optimal_dim_mm = log_d_mm;
    summary_.optimal_spacing_mm = rafter_sp_mm;
    summary_.achieved_sf = sf;
    summary_.max_deflection_mm = defl;
    summary_.estimated_mass_kg = 2600.0 * (log_d_mm / 200.0);
    summary_.code_compliant = (sf >= 1.4);
    char buf[128];
    std::snprintf(buf, sizeof(buf), "EC5 Scots Pine C24: Log D=%.0f mm, Rafters @ %.0f mm (SF=%.2f)",
                  log_d_mm, rafter_sp_mm, sf);
    summary_.design_recommendation = buf;

    for (int side = -1; side <= 1; side += 2) {
      for (int row = 0; row < 5; ++row) {
        nodes_.push_back({0.0, 0.05 + row * 0.06, side * 0.28, 0.64, 0.052, 0.055, 6.0 / sf, sf, 0.0, 0, false});
      }
      nodes_.push_back({0.0, 0.36, side * 0.16, 0.68, 0.04, 0.28, 12.0 / sf, sf, sf < 1.1 ? 0.8 : 0.0, 1, sf < 1.0});
    }
  } else if (cfg_.preset == CivilAsphaltV3Preset::CableStayedBridge) {
    // 3D Cable-Stayed Bridge Pylons + Stay Cables + Deck Overload Collapse
    const double load_kpa = clampVal(cfg_.live_load_or_temp * 4.0, 4.0, 120.0);
    const double sf = clampVal(52.0 / std::max(1.0, load_kpa), 0.35, 6.0);
    int failed = 0;
    // Two tall pylons
    nodes_.push_back({-0.36, 0.28, 0.0, 0.06, 0.56, 0.24, 180.0 / sf, sf * 1.4, 0.0, 0, false});
    nodes_.push_back({0.36, 0.28, 0.0, 0.06, 0.56, 0.24, 180.0 / sf, sf * 1.4, 0.0, 0, false});
    // 10 deck spans + 8 stay cables
    for (int i = 0; i < 10; ++i) {
      const double x = -0.54 + static_cast<double>(i) * 0.12;
      const double mid = 1.0 - std::abs(x) / 0.60;
      const bool fail = (sf < 1.0 && mid > 0.35);
      if (fail) ++failed;
      const double sag = fail ? (-0.18 * mid * std::min(1.0, time_s_ * 1.8)) : (-0.025 * mid / sf);
      nodes_.push_back({x, 0.14 + sag, 0.0, 0.11, 0.032, 0.20, 240.0 * mid / sf, sf, fail ? 1.0 : 0.15, 0, fail});
    }
    for (int c = 0; c < 6; ++c) {
      const double x = -0.25 + static_cast<double>(c) * 0.10;
      nodes_.push_back({x, 0.34, 0.08, 0.012, 0.24, 0.012, 480.0 / sf, sf, sf < 1.0 ? 0.9 : 0.1, 1, sf < 1.0});
    }
    summary_.optimal_dim_mm = 110.0;
    summary_.optimal_spacing_mm = 12000.0;
    summary_.achieved_sf = sf;
    summary_.max_deflection_mm = 42.0 / std::max(0.25, sf);
    summary_.failed_members = failed;
    summary_.code_compliant = (failed == 0 && sf >= 1.5);
    summary_.design_recommendation = failed > 0 ? "DECK COLLAPSE — INCREASE STAY CABLE SECTION" : "Bridge Deck & Cables Within EC3 Limit";
  } else {
    // Heavy Multi-Axle Truck / 65-ton Tracked Tank on Hot/Frozen Asphalt: Miner Alligator Fatigue Cracking + Rutting!
    const double axle_kn = clampVal(cfg_.span_or_axle_val * 55.0, 40.0, 320.0);
    const double temp_c = clampVal(cfg_.live_load_or_temp * 3.0, -25.0, 62.0);
    // WLF viscoelastic asphalt stiffness drops dramatically above 35 C; freezes brittle below -10 C!
    const double e_asph_mpa = clampVal(6200.0 * std::exp(-0.068 * (temp_c - 15.0)), 220.0, 22000.0);
    const double eps_t = (axle_kn / 100.0) * (1600.0 / std::max(250.0, e_asph_mpa)) * 2.2e-4;
    // Asphalt Institute MS-1 fatigue law: N_f = 0.0796 * eps_t^(-3.291) * |E*_psi|^(-0.854)
    const double e_asph_psi = e_asph_mpa * 145.0377;
    const double n_allow = std::max(800.0, 0.0796 * std::pow(std::max(1.0e-5, eps_t), -3.291) * std::pow(e_asph_psi, -0.854));
    const double miner_d = clampVal(50000.0 / n_allow, 0.02, 2.5);
    const double alligator_pct = clampVal((miner_d - 0.35) * 65.0, 0.0, 98.0);
    const double rut_mm = clampVal(1.8 * std::pow(axle_kn / 80.0, 1.55) * std::exp(0.055 * (temp_c - 20.0)), 0.4, 48.0);
    const double sf = clampVal(12.5 / std::max(0.5, rut_mm), 0.25, 8.0);

    summary_.optimal_dim_mm = clampVal(120.0 + rut_mm * 3.5, 120.0, 320.0);
    summary_.achieved_sf = sf;
    summary_.alligator_crack_pct = alligator_pct;
    summary_.rut_depth_mm = rut_mm;
    summary_.max_deflection_mm = rut_mm;
    summary_.failed_members = (rut_mm >= 12.5 || alligator_pct > 35.0) ? 4 : 0;
    summary_.code_compliant = (summary_.failed_members == 0);
    summary_.design_recommendation = summary_.code_compliant
        ? "Asphalt Pavement Intact (< 12.5 mm Rut Limit)"
        : "ALLIGATOR FATIGUE CRACKING & SEVERE RUTTING — THICKEN BASE";

    const double wheel_x = -0.35 + std::fmod(time_s_ * 0.28, 0.70);
    // 6x5 asphalt road grid with wheel tracks & alligator fracture zones
    for (int iz = -2; iz <= 2; ++iz) {
      for (int ix = -3; ix <= 3; ++ix) {
        const double x = static_cast<double>(ix) * 0.12;
        const double z = static_cast<double>(iz) * 0.10;
        const bool in_track = (std::abs(std::abs(z) - 0.10) < 0.06);
        const double r_drop = in_track ? (-0.0022 * rut_mm) : (0.0006 * rut_mm);  // Shoving heave beside wheel rut!
        const double dmg = in_track ? clampVal(alligator_pct * 0.01, 0.0, 1.0) : 0.05;
        nodes_.push_back({x, r_drop, z, 0.112, 0.048, 0.094, axle_kn * 0.008, sf, dmg, 0, dmg > 0.45});
      }
    }
    // Moving multi-axle heavy truck bogies
    for (int a = 0; a < 3; ++a) {
      nodes_.push_back({wheel_x - a * 0.14, 0.08, 0.10, 0.075, 0.075, 0.05, axle_kn, sf, 0.0, 2, false});
      nodes_.push_back({wheel_x - a * 0.14, 0.08, -0.10, 0.075, 0.075, 0.05, axle_kn, sf, 0.0, 2, false});
    }
  }
}

CivilAsphaltV3Summary CivilBuildingAsphaltV3Solver::step(double dt_s) {
  time_s_ += clampVal(dt_s, 0.005, 0.05);
  evaluate();
  return summary_;
}

}  // namespace ms
