// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/structural_codecheck_cad_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;
}

StructuralCodeElement parseStructuralCodeElement(std::string_view name) noexcept {
  if (name == "rc_beam" || name == "beam") return StructuralCodeElement::RcBeamStirrups;
  if (name == "pile_cap" || name == "piles") return StructuralCodeElement::PileCapFoundation;
  if (name == "steel_truss" || name == "steel") return StructuralCodeElement::SteelTrussBuckling;
  if (name == "timber_glulam" || name == "timber") return StructuralCodeElement::TimberGlulamFire;
  if (name == "retaining_wall" || name == "retaining") return StructuralCodeElement::RetainingWallGeo;
  return StructuralCodeElement::RcSlabPunching;
}

StructuralCodeCheckCad3DSolver::StructuralCodeCheckCad3DSolver(const StructuralCodeConfig& cfg) : cfg_(cfg) {
  (void)evaluate();
}

StructuralCodeCheckResult StructuralCodeCheckCad3DSolver::evaluate() {
  res_ = {};
  const double L = std::clamp(cfg_.span_or_height_m, 1.5, 24.0);
  const double h_m = std::clamp(cfg_.thickness_or_depth_mm, 100.0, 1500.0) * 1e-3;
  const double b_m = std::clamp(cfg_.width_m, 0.25, 12.0);
  const double fcd = 0.85 * std::clamp(cfg_.concrete_fck_mpa, 16.0, 90.0) / 1.5;   // EN 1992-1-1 alpha_cc=0.85, gamma_c=1.5
  const double fyd = std::clamp(cfg_.steel_fyk_mpa, 235.0, 690.0) / 1.15;          // gamma_s=1.15
  const double qk = std::clamp(cfg_.live_load_kpa, 1.0, 120.0);

  if (cfg_.element == StructuralCodeElement::RcSlabPunching || cfg_.element == StructuralCodeElement::RcBeamStirrups) {
    res_.code_standard = "EN 1992-1-1 (Eurocode 2) / SP 63.13330";
    const double bw = (cfg_.element == StructuralCodeElement::RcBeamStirrups) ? std::min(b_m, 0.60) : 1.0;
    const double gk = 25.0 * h_m + 1.5;  // Self-weight + screed [kN/m^2]
    const double qd = (1.35 * gk + 1.50 * qk) * bw;
    res_.design_moment_knm = qd * L * L / 8.0;
    res_.design_shear_kn = 0.5 * qd * L;

    const double cover_m = 0.030;
    const double d_m = std::max(0.06, h_m - cover_m - 0.008);
    // EC2 rectangular stress block: K = M_Ed / (b * d^2 * fck)
    const double K = (res_.design_moment_knm * 1e-3) / (bw * d_m * d_m * cfg_.concrete_fck_mpa);
    const double z_m = d_m * std::clamp(0.5 + std::sqrt(std::max(0.01, 0.25 - K / 1.134)), 0.72, 0.95);
    const double as_min = std::max(0.26 * (0.3 * std::cbrt(cfg_.concrete_fck_mpa * cfg_.concrete_fck_mpa) / cfg_.steel_fyk_mpa), 0.0013) * (bw * 1000.0) * (d_m * 1000.0);
    res_.as_required_mm2 = std::max(as_min, (res_.design_moment_knm * 1e6) / (fyd * z_m * 1000.0));

    // Auto-select standard rebar diameter & spacing
    const int cand_d[4] = {12, 16, 20, 25};
    res_.bar_diameter_mm = 16;
    res_.bar_spacing_mm = 150;
    for (int d_bar : cand_d) {
      const double a1 = 0.25 * kPi * d_bar * d_bar;
      const double spacing = std::floor((a1 * bw * 1000.0) / std::max(1.0, res_.as_required_mm2) / 10.0) * 10.0;
      if (spacing >= 100.0 && spacing <= 220.0) {
        res_.bar_diameter_mm = d_bar;
        res_.bar_spacing_mm = static_cast<int>(spacing);
        break;
      }
    }
    const double a_bar = 0.25 * kPi * res_.bar_diameter_mm * res_.bar_diameter_mm;
    const int n_bars = std::max(2, static_cast<int>(std::ceil((bw * 1000.0) / static_cast<double>(res_.bar_spacing_mm))));
    res_.as_provided_mm2 = n_bars * a_bar;
    const double m_rd_knm = res_.as_provided_mm2 * fyd * z_m * 1e-3;
    res_.uls_flexure_util = res_.design_moment_knm / std::max(1.0, m_rd_knm);

    // EC2 shear / punching check v_Rd,c
    const double k_sz = std::min(2.0, 1.0 + std::sqrt(0.20 / d_m));
    const double rho_l = std::min(0.02, res_.as_provided_mm2 / (bw * 1000.0 * d_m * 1000.0));
    const double v_rdc_mpa = std::max(0.035 * std::pow(k_sz, 1.5) * std::sqrt(cfg_.concrete_fck_mpa),
                                      0.12 * k_sz * std::cbrt(100.0 * rho_l * cfg_.concrete_fck_mpa));
    const double v_rdc_kn = v_rdc_mpa * bw * d_m * 1000.0;
    res_.uls_shear_or_punch_util = res_.design_shear_kn / std::max(1.0, v_rdc_kn);
    res_.stirrup_spacing_mm = (res_.uls_shear_or_punch_util > 0.85) ? 100 : 180;

    // SLS deflection & crack width w_k
    const double ecm_mpa = 22000.0 * std::pow((cfg_.concrete_fck_mpa + 8.0) / 10.0, 0.3);
    const double I_eff = 0.55 * bw * h_m * h_m * h_m / 12.0;
    const double q_sls = (gk + 0.6 * qk) * bw;
    res_.sls_deflection_mm = (5.0 * q_sls * 1e3 * std::pow(L, 4.0)) / (384.0 * ecm_mpa * 1e6 * I_eff) * 1000.0;
    res_.sls_deflection_limit_mm = (L * 1000.0) / 250.0;
    const double sig_s = (res_.design_moment_knm * 0.65 / std::max(1.0, m_rd_knm)) * fyd;
    res_.crack_width_wk_mm = std::clamp(0.00085 * sig_s * (res_.bar_diameter_mm / 16.0), 0.04, 0.85);
    res_.min_safety_factor = 1.0 / std::max({res_.uls_flexure_util, res_.uls_shear_or_punch_util, res_.sls_deflection_mm / res_.sls_deflection_limit_mm, 0.1});
    res_.code_passed = (res_.uls_flexure_util <= 1.0) && (res_.uls_shear_or_punch_util <= 1.0) &&
                       (res_.sls_deflection_mm <= res_.sls_deflection_limit_mm) && (res_.crack_width_wk_mm <= 0.30);
    std::ostringstream lbl;
    lbl << "Bottom: D" << res_.bar_diameter_mm << " @ " << res_.bar_spacing_mm << " mm | Stirrups: D8 @ " << res_.stirrup_spacing_mm << " mm";
    res_.bar_schedule_label = lbl.str();
  } else if (cfg_.element == StructuralCodeElement::PileCapFoundation) {
    res_.code_standard = "EN 1997-1 (Eurocode 7) / SP 24.13330";
    const double pile_d = std::clamp(h_m, 0.30, 1.20);
    const double pile_len = std::clamp(L * 1.5, 4.0, 24.0);
    const double phi_rad = cfg_.soil_phi_deg * kPi / 180.0;
    const double qs_kpa = 22.0 + 95.0 * std::tan(phi_rad);
    const double qb_kpa = 450.0 + 3600.0 * std::tan(phi_rad) * std::tan(phi_rad);
    const double r_pile_kn = (qs_kpa * kPi * pile_d * pile_len + qb_kpa * 0.25 * kPi * pile_d * pile_d) / 1.4;
    const int n_piles = 4;
    const double col_load_kn = qk * b_m * L * 1.4;
    res_.design_shear_kn = col_load_kn;
    res_.design_moment_knm = col_load_kn * 0.35 * pile_d;
    res_.uls_shear_or_punch_util = col_load_kn / std::max(1.0, n_piles * r_pile_kn);
    res_.uls_flexure_util = res_.uls_shear_or_punch_util * 0.78;
    res_.as_required_mm2 = (res_.design_moment_knm * 1e6) / (fyd * 0.65 * 1000.0);
    res_.as_provided_mm2 = std::max(res_.as_required_mm2 * 1.18, 1600.0);
    res_.bar_diameter_mm = 20;
    res_.bar_spacing_mm = 150;
    res_.sls_deflection_mm = 4.5 + 18.0 * res_.uls_shear_or_punch_util;
    res_.sls_deflection_limit_mm = 25.0;
    res_.min_safety_factor = (n_piles * r_pile_kn) / std::max(1.0, col_load_kn);
    res_.code_passed = (res_.min_safety_factor >= 1.0) && (res_.sls_deflection_mm <= res_.sls_deflection_limit_mm);
    res_.bar_schedule_label = "4x Bored Piles + Pile Cap Mat D20 @ 150 mm";
  } else if (cfg_.element == StructuralCodeElement::SteelTrussBuckling) {
    res_.code_standard = "EN 1993-1-1 (Eurocode 3) / SP 16.13330";
    const double fy = std::clamp(cfg_.steel_fyk_mpa, 235.0, 690.0);
    const double E_mpa = 210000.0;
    const double A_mm2 = 4200.0 * (h_m / 0.22);
    const double r_gyr_mm = 0.28 * h_m * 1000.0;
    const double lambda_1 = kPi * std::sqrt(E_mpa / fy);
    const double lambda_bar = (L * 1000.0 / std::max(10.0, r_gyr_mm)) / lambda_1;
    const double alpha = 0.34;  // Buckling curve b
    const double phi = 0.5 * (1.0 + alpha * (lambda_bar - 0.2) + lambda_bar * lambda_bar);
    const double chi = std::min(1.0, 1.0 / (phi + std::sqrt(std::max(1e-6, phi * phi - lambda_bar * lambda_bar))));
    const double n_brd_kn = chi * A_mm2 * fy / 1.0 / 1000.0;
    const double n_ed_kn = qk * b_m * L * 1.5;
    res_.design_shear_kn = n_ed_kn;
    res_.design_moment_knm = n_ed_kn * L * 0.04;
    res_.uls_flexure_util = n_ed_kn / std::max(1.0, n_brd_kn);
    res_.uls_shear_or_punch_util = res_.uls_flexure_util * 0.65;
    res_.sls_deflection_mm = (L * 1000.0 / 400.0) * res_.uls_flexure_util;
    res_.sls_deflection_limit_mm = L * 1000.0 / 300.0;
    res_.min_safety_factor = 1.0 / std::max(0.05, res_.uls_flexure_util);
    res_.code_passed = (res_.uls_flexure_util <= 1.0);
    res_.bar_schedule_label = "HEB Steel Profile + Gusset Welds (EC3 Curve b)";
  } else if (cfg_.element == StructuralCodeElement::TimberGlulamFire) {
    res_.code_standard = "EN 1995-1-1 / EN 1995-1-2 (Eurocode 5 Fire) / SP 64.13330";
    const double beta0_mm_min = 0.65;  // Softwood glulam charring rate [mm/min]
    const double d_char_mm = beta0_mm_min * std::clamp(cfg_.fire_minutes, 0.0, 120.0);
    const double b_eff_m = std::max(0.04, 0.20 - 2.0 * d_char_mm * 1e-3);
    const double h_eff_m = std::max(0.08, h_m - d_char_mm * 1e-3);
    const double qd = (1.35 * 1.8 + 1.5 * qk) * 1.2;
    res_.design_moment_knm = qd * L * L / 8.0;
    const double W_eff = b_eff_m * h_eff_m * h_eff_m / 6.0;
    const double fmd_mpa = 28.0 * 0.80 / 1.25;  // GL28h k_mod=0.80, gamma_M=1.25
    const double m_rd_knm = fmd_mpa * W_eff * 1000.0;
    res_.uls_flexure_util = res_.design_moment_knm / std::max(0.1, m_rd_knm);
    res_.uls_shear_or_punch_util = (0.5 * qd * L) / std::max(0.1, 2.5 * b_eff_m * h_eff_m * 1000.0);
    res_.sls_deflection_mm = (5.0 * qk * 1.2e3 * std::pow(L, 4.0)) / (384.0 * 12600e6 * (b_eff_m * h_eff_m * h_eff_m * h_eff_m / 12.0)) * 1000.0;
    res_.sls_deflection_limit_mm = L * 1000.0 / 300.0;
    res_.min_safety_factor = 1.0 / std::max({res_.uls_flexure_util, res_.uls_shear_or_punch_util, 0.1});
    res_.code_passed = (res_.uls_flexure_util <= 1.0) && (res_.sls_deflection_mm <= res_.sls_deflection_limit_mm);
    res_.bar_schedule_label = "GL28h Timber Residual Core (d_char=" + std::to_string(static_cast<int>(d_char_mm)) + "mm)";
  } else {
    res_.code_standard = "EN 1997-1 Cantilever Retaining Wall (Rankine Ka)";
    const double H = std::clamp(L, 2.0, 10.0);
    const double B = std::max(0.65 * H, b_m * 0.65);
    const double phi_rad = cfg_.soil_phi_deg * kPi / 180.0;
    const double Ka = std::pow(std::tan(kPi * 0.25 - 0.5 * phi_rad), 2.0);
    const double gamma_s = 19.0;  // kN/m^3
    const double Pa_kn = 0.5 * Ka * gamma_s * H * H + Ka * qk * H;
    const double W_wall = 25.0 * (h_m * H + 0.45 * B) + gamma_s * H * (0.65 * B);
    res_.design_shear_kn = Pa_kn;
    res_.design_moment_knm = 0.5 * Ka * gamma_s * H * H * (H / 3.0) + Ka * qk * H * (0.5 * H);
    res_.geotech_sliding_sf = (W_wall * std::tan(0.85 * phi_rad)) / std::max(1.0, Pa_kn);
    res_.geotech_overturn_sf = (W_wall * 0.55 * B) / std::max(1.0, res_.design_moment_knm);
    res_.uls_flexure_util = 1.0 / std::max(0.1, res_.geotech_overturn_sf / 1.5);
    res_.uls_shear_or_punch_util = 1.0 / std::max(0.1, res_.geotech_sliding_sf / 1.5);
    res_.as_required_mm2 = (res_.design_moment_knm * 1e6) / (fyd * std::max(0.12, h_m - 0.05) * 900.0);
    res_.as_provided_mm2 = res_.as_required_mm2 * 1.15;
    res_.bar_diameter_mm = 16;
    res_.bar_spacing_mm = 140;
    res_.min_safety_factor = std::min(res_.geotech_sliding_sf, res_.geotech_overturn_sf);
    res_.code_passed = (res_.geotech_sliding_sf >= 1.5) && (res_.geotech_overturn_sf >= 2.0);
    res_.bar_schedule_label = "Stem Vertical D16 @ 140 mm | Heel Top D16 @ 150 mm";
  }

  (void)fcd;
  res_.verdict = res_.code_passed ? "CODE PASS (SAFE)" : "CODE FAIL (INCREASE SECTION / REBAR)";
  generate3DRebarCage();
  return res_;
}

void StructuralCodeCheckCad3DSolver::generate3DRebarCage() {
  bars_.clear();
  const double L = std::clamp(cfg_.span_or_height_m, 1.5, 12.0);
  const double h = std::clamp(cfg_.thickness_or_depth_mm, 120.0, 1000.0) * 1e-3;
  const double w = std::clamp(cfg_.width_m, 0.35, 3.0);
  const int n_long = 6;
  for (int i = 0; i < n_long; ++i) {
    const double z = -0.42 * w + 0.84 * w * static_cast<double>(i) / static_cast<double>(n_long - 1);
    bars_.push_back({-0.48 * L, 0.04, z, 0.48 * L, 0.04, z, static_cast<double>(res_.bar_diameter_mm), false});
    bars_.push_back({-0.48 * L, h - 0.04, z, 0.48 * L, h - 0.04, z, 12.0, false});
  }
  const int n_stir = 10;
  for (int i = 0; i < n_stir; ++i) {
    const double x = -0.45 * L + 0.90 * L * static_cast<double>(i) / static_cast<double>(n_stir - 1);
    bars_.push_back({x, 0.03, -0.44 * w, x, h - 0.03, -0.44 * w, 8.0, true});
    bars_.push_back({x, 0.03, 0.44 * w, x, h - 0.03, 0.44 * w, 8.0, true});
  }
}

std::string StructuralCodeCheckCad3DSolver::exportEngineeringDossierHtml() const {
  std::ostringstream h;
  h << std::fixed << std::setprecision(2)
    << "<!DOCTYPE html><html lang=\"en\"><head><meta charset=\"UTF-8\">"
    << "<title>Material Simulator 8.0 Structural Code-Check Dossier</title>"
    << "<style>body{font-family:system-ui,sans-serif;max-width:860px;margin:20px auto;color:#111}"
    << "table{width:100%;border-collapse:collapse;margin:12px 0}th,td{border:1px solid #cbd5e1;padding:6px 10px;text-align:left}"
    << ".pass{color:#15803d;font-weight:700}.fail{color:#b91c1c;font-weight:700}</style></head><body>"
    << "<h1>Structural Engineering Design Dossier (" << res_.code_standard << ")</h1>"
    << "<p>Verdict: <span class=\"" << (res_.code_passed ? "pass" : "fail") << "\">" << res_.verdict << "</span></p>"
    << "<table><tr><th>Metric</th><th>Calculated</th><th>Limit / Status</th></tr>"
    << "<tr><td>Design Moment M_Ed</td><td>" << res_.design_moment_knm << " kN*m</td><td>ULS Flexure Util: " << (res_.uls_flexure_util * 100.0) << "%</td></tr>"
    << "<tr><td>Design Shear / Axial</td><td>" << res_.design_shear_kn << " kN</td><td>ULS Shear/Buckling Util: " << (res_.uls_shear_or_punch_util * 100.0) << "%</td></tr>"
    << "<tr><td>Reinforcement Schedule</td><td>" << res_.bar_schedule_label << "</td><td>As_req=" << res_.as_required_mm2 << " / As_prov=" << res_.as_provided_mm2 << " mm2</td></tr>"
    << "<tr><td>SLS Deflection / Crack</td><td>" << res_.sls_deflection_mm << " mm (wk=" << res_.crack_width_wk_mm << " mm)</td><td>Limit L/250=" << res_.sls_deflection_limit_mm << " mm</td></tr>"
    << "<tr><td>Minimum Safety Factor</td><td>" << res_.min_safety_factor << "</td><td>" << res_.verdict << "</td></tr>"
    << "</table></body></html>\n";
  return h.str();
}

std::string StructuralCodeCheckCad3DSolver::statusJson() const {
  std::ostringstream o;
  o << std::fixed << std::setprecision(3)
    << "{\"standard\":\"" << res_.code_standard
    << "\",\"m_ed_knm\":" << res_.design_moment_knm
    << ",\"v_ed_kn\":" << res_.design_shear_kn
    << ",\"as_req_mm2\":" << res_.as_required_mm2
    << ",\"as_prov_mm2\":" << res_.as_provided_mm2
    << ",\"flex_util\":" << res_.uls_flexure_util
    << ",\"shear_util\":" << res_.uls_shear_or_punch_util
    << ",\"defl_mm\":" << res_.sls_deflection_mm
    << ",\"wk_mm\":" << res_.crack_width_wk_mm
    << ",\"sf\":" << res_.min_safety_factor
    << ",\"passed\":" << (res_.code_passed ? "true" : "false")
    << ",\"schedule\":\"" << res_.bar_schedule_label
    << "\",\"verdict\":\"" << res_.verdict << "\"}";
  return o.str();
}

}  // namespace ms
