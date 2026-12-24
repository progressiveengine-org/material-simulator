// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/virtual_material_lab_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace ms {

VirtualTestType parseVirtualTestType(std::string_view name) noexcept {
  if (name == "charpy" || name == "impact" || name == "dbtt") return VirtualTestType::CharpyImpact;
  if (name == "bend" || name == "3pb" || name == "flexural") return VirtualTestType::ThreePointBend;
  if (name == "vickers" || name == "indent" || name == "hardness") return VirtualTestType::VickersIndenter;
  return VirtualTestType::InstronTensile;
}

const char* virtualTestTypeName(VirtualTestType t) noexcept {
  switch (t) {
    case VirtualTestType::InstronTensile: return "ASTM E8 Instron Tensile";
    case VirtualTestType::CharpyImpact: return "ASTM E23 Charpy V-Notch DBTT";
    case VirtualTestType::ThreePointBend: return "ASTM C293 3-Point Bending";
    case VirtualTestType::VickersIndenter: return "ASTM E92 Vickers Diamond Indenter";
  }
  return "ASTM E8 Instron Tensile";
}

double VirtualMaterialLabSolver::analyticalVickersHv(double force_kgf, double diag_mm) noexcept {
  // 2 * sin(136 deg / 2) = 1.8543679...
  const double d = std::max(1e-4, diag_mm);
  return 1.8543679 * std::max(0.01, force_kgf) / (d * d);
}

double VirtualMaterialLabSolver::analyticalConsidereStrain(double hardening_n) noexcept {
  return std::clamp(hardening_n, 0.01, 0.85);
}

double VirtualMaterialLabSolver::analyticalCharpyDbttJ(
    double temp_c, double t_trans_c, double lower_shelf_j, double upper_shelf_j, double width_c) noexcept {
  const double w = std::max(5.0, width_c);
  return lower_shelf_j + 0.5 * (upper_shelf_j - lower_shelf_j) * (1.0 + std::tanh((temp_c - t_trans_c) / w));
}

VirtualMaterialLabSolver::VirtualMaterialLabSolver(const VirtualTestConfig& cfg) {
  configure(cfg);
}

void VirtualMaterialLabSolver::loadMaterialParams() {
  const auto& m = cfg_.material_name;
  if (m.find("4340") != std::string::npos || m.find("RHA") != std::string::npos) {
    youngs_gpa_ = 205.0; jc_a_mpa_ = 792.0; jc_b_mpa_ = 510.0; jc_n_ = 0.26; jc_c_ = 0.014;
    melt_c_ = 1520.0; frac_strain_ = 0.19; dbtt_c_ = -35.0; lower_j_ = 18.0; upper_j_ = 135.0; base_hv_ = 335.0;
  } else if (m.find("6061") != std::string::npos || m.find("Al") != std::string::npos) {
    youngs_gpa_ = 69.0; jc_a_mpa_ = 276.0; jc_b_mpa_ = 114.0; jc_n_ = 0.22; jc_c_ = 0.002;
    melt_c_ = 652.0; frac_strain_ = 0.22; dbtt_c_ = -180.0; lower_j_ = 45.0; upper_j_ = 68.0; base_hv_ = 107.0;
  } else if (m.find("Ti") != std::string::npos) {
    youngs_gpa_ = 114.0; jc_a_mpa_ = 896.0; jc_b_mpa_ = 656.0; jc_n_ = 0.18; jc_c_ = 0.013;
    melt_c_ = 1605.0; frac_strain_ = 0.15; dbtt_c_ = -120.0; lower_j_ = 28.0; upper_j_ = 52.0; base_hv_ = 349.0;
  } else if (m.find("SiC") != std::string::npos || m.find("Ceramic") != std::string::npos) {
    youngs_gpa_ = 415.0; jc_a_mpa_ = 380.0; jc_b_mpa_ = 20.0; jc_n_ = 0.04; jc_c_ = 0.005;
    melt_c_ = 2730.0; frac_strain_ = 0.012; dbtt_c_ = 800.0; lower_j_ = 2.5; upper_j_ = 4.0; base_hv_ = 2650.0;
  } else if (m.find("Concrete") != std::string::npos) {
    youngs_gpa_ = 35.0; jc_a_mpa_ = 42.0; jc_b_mpa_ = 8.0; jc_n_ = 0.05; jc_c_ = 0.008;
    melt_c_ = 1350.0; frac_strain_ = 0.006; dbtt_c_ = 400.0; lower_j_ = 3.0; upper_j_ = 5.0; base_hv_ = 85.0;
  } else if (m.find("Rubber") != std::string::npos) {
    youngs_gpa_ = 0.012; jc_a_mpa_ = 3.5; jc_b_mpa_ = 21.0; jc_n_ = 0.65; jc_c_ = 0.030;
    melt_c_ = 220.0; frac_strain_ = 0.95; dbtt_c_ = -52.0; lower_j_ = 4.0; upper_j_ = 85.0; base_hv_ = 12.0;
  } else {  // Default: Structural Steel S355J2
    youngs_gpa_ = 210.0; jc_a_mpa_ = 355.0; jc_b_mpa_ = 410.0; jc_n_ = 0.24; jc_c_ = 0.018;
    melt_c_ = 1520.0; frac_strain_ = 0.28; dbtt_c_ = -15.0; lower_j_ = 14.0; upper_j_ = 185.0; base_hv_ = 175.0;
  }
}

void VirtualMaterialLabSolver::configure(const VirtualTestConfig& cfg) {
  cfg_ = cfg;
  loadMaterialParams();
  reset();
}

void VirtualMaterialLabSolver::reset() {
  time_s_ = 0.0;
  summary_ = {};
  summary_.yield_mpa = jc_a_mpa_;
  summary_.youngs_gpa = youngs_gpa_;
  summary_.pendulum_angle_rad = -1.95;
  rebuildSlices();
}

void VirtualMaterialLabSolver::rebuildSlices() {
  slices_.clear();
  constexpr int kN = 16;
  slices_.reserve(kN);
  for (int i = 0; i < kN; ++i) {
    const double u = static_cast<double>(i) / static_cast<double>(kN - 1) - 0.5;
    SpecimenSlice3D sl{};
    if (cfg_.test_type == VirtualTestType::InstronTensile) {
      sl.x = 0.0;
      sl.y = u * 0.28;
      sl.z = 0.0;
      const double end_flare = (std::abs(u) > 0.34) ? 1.55 : 1.0;
      sl.rx = 0.018 * end_flare;
      sl.ry = 0.018;
      sl.rz = 0.018 * end_flare;
    } else if (cfg_.test_type == VirtualTestType::CharpyImpact || cfg_.test_type == VirtualTestType::ThreePointBend) {
      sl.x = u * 0.36;
      sl.y = 0.0;
      sl.z = 0.0;
      sl.rx = 0.023;
      sl.ry = (std::abs(u) < 0.06 && cfg_.test_type == VirtualTestType::CharpyImpact) ? 0.020 : 0.028;
      sl.rz = 0.028;
    } else {  // Vickers flat polished coupon
      sl.x = u * 0.26;
      sl.y = -0.02;
      sl.z = 0.0;
      sl.rx = 0.020;
      sl.ry = 0.040;
      sl.rz = 0.090;
    }
    slices_.push_back(sl);
  }
}

VirtualTestSummary VirtualMaterialLabSolver::step(double dt_s) {
  const double dt = std::clamp(dt_s, 0.002, 0.15);
  time_s_ += dt;

  // Thermal softening (Johnson-Cook T*) & strain-rate hardening
  const double t_star = std::clamp((cfg_.test_temp_c - 20.0) / std::max(100.0, melt_c_ - 20.0), 0.0, 0.92);
  const double th_fac = std::max(0.18, 1.0 - t_star);
  const double sr_fac = 1.0 + jc_c_ * std::log(std::max(1.0, cfg_.strain_rate_s1 / 0.001));
  const double sy_eff = jc_a_mpa_ * th_fac * sr_fac;
  const double e_eff_gpa = youngs_gpa_ * std::max(0.35, 1.0 - 0.32 * t_star);
  const double eps_u = analyticalConsidereStrain(jc_n_);
  const double uts_eff = (jc_a_mpa_ + jc_b_mpa_ * std::pow(eps_u, jc_n_)) * th_fac * sr_fac;

  summary_.yield_mpa = sy_eff;
  summary_.uts_mpa = uts_eff;
  summary_.youngs_gpa = e_eff_gpa;
  summary_.progress_01 = std::clamp(time_s_ / 3.2, 0.0, 1.0);

  if (cfg_.test_type == VirtualTestType::InstronTensile) {
    const double target_eps = std::min(1.15, frac_strain_ * 1.15);
    const double eps = summary_.progress_01 * target_eps;
    summary_.strain = eps;
    summary_.displacement_mm = eps * 100.0;  // 100 mm gauge length
    const double eps_y = sy_eff / std::max(1.0, e_eff_gpa * 1000.0);

    if (eps >= frac_strain_) {
      summary_.fractured = true;
      summary_.stress_mpa = 0.0;
      summary_.force_kn = 0.0;
      summary_.necking_ratio = 0.56;
      summary_.status = "FRACTURED (CUP-AND-CONE SPLIT)";
    } else if (eps <= eps_y) {
      summary_.stress_mpa = eps * e_eff_gpa * 1000.0;
      summary_.necking_ratio = 1.0 - 0.3 * eps;
      summary_.status = "ELASTIC LINEAR REGION";
    } else {
      const double ep = eps - eps_y;
      double sig_true = (jc_a_mpa_ + jc_b_mpa_ * std::pow(std::max(1e-5, ep), jc_n_)) * th_fac * sr_fac;
      if (eps > eps_u) {
        // Post-Considere localized necking softens engineering stress
        const double neck_p = std::clamp((eps - eps_u) / std::max(0.01, frac_strain_ - eps_u), 0.0, 1.0);
        summary_.necking_ratio = 1.0 - 0.42 * neck_p;
        summary_.stress_mpa = sig_true * (1.0 - 0.30 * neck_p * neck_p);
        summary_.status = "CONSIDERE NECKING INSTABILITY";
      } else {
        summary_.necking_ratio = 1.0 / std::sqrt(1.0 + eps);
        summary_.stress_mpa = sig_true;
        summary_.status = "PLASTIC WORK HARDENING";
      }
    }
    const double area_mm2 = 120.0;
    summary_.force_kn = summary_.stress_mpa * area_mm2 * 1.0e-3;
    summary_.absorbed_energy_j = summary_.stress_mpa * eps * 12.0;

    // Deform dogbone slices + split cleanly into two halves upon fracture
    const int n = static_cast<int>(slices_.size());
    for (int i = 0; i < n; ++i) {
      const double u = static_cast<double>(i) / static_cast<double>(n - 1) - 0.5;
      const double stretch = 1.0 + std::min(eps, frac_strain_);
      double y = u * 0.28 * stretch;
      if (summary_.fractured) {
        const double gap = 0.025 + 0.06 * std::clamp((time_s_ - 2.6), 0.0, 0.8);
        y += (u >= 0.0) ? gap : -gap;
      }
      const double local_neck = (std::abs(u) < 0.26)
          ? (1.0 - (1.0 - summary_.necking_ratio) * std::exp(-u * u * 36.0))
          : 1.0;
      const double end_flare = (std::abs(u) > 0.34) ? 1.55 : 1.0;
      slices_[static_cast<std::size_t>(i)].y = y;
      slices_[static_cast<std::size_t>(i)].rx = 0.018 * end_flare * local_neck;
      slices_[static_cast<std::size_t>(i)].rz = 0.018 * end_flare * local_neck;
      slices_[static_cast<std::size_t>(i)].stress_mpa = summary_.stress_mpa * (1.0 / std::max(0.45, local_neck));
      slices_[static_cast<std::size_t>(i)].separated = summary_.fractured;
    }
  } else if (cfg_.test_type == VirtualTestType::CharpyImpact) {
    const double kv_j = analyticalCharpyDbttJ(cfg_.test_temp_c, dbtt_c_, lower_j_, upper_j_, 36.0);
    // Swinging pendulum: -1.95 rad -> impact at 0.0 rad (progress=0.5) -> follow-through
    const double p = summary_.progress_01;
    const double max_follow = std::clamp(1.95 * (1.0 - kv_j / 300.0), 0.25, 1.88);
    summary_.pendulum_angle_rad = (p < 0.5)
        ? (-1.95 + 3.90 * p)
        : (max_follow * ((p - 0.5) / 0.5));
    summary_.absorbed_energy_j = (p >= 0.5) ? kv_j : 0.0;
    summary_.fractured = (p >= 0.5);
    summary_.stress_mpa = (p >= 0.45 && p <= 0.60) ? uts_eff * 1.35 : 0.0;
    summary_.force_kn = summary_.stress_mpa * 0.08;
    summary_.status = !summary_.fractured
        ? "PENDULUM SWINGING (300 J)"
        : (cfg_.test_temp_c < dbtt_c_ ? "BRITTLE CLEAVAGE (BELOW DBTT)" : "DUCTILE SHEAR FRACTURE (UPPER SHELF)");

    const int n = static_cast<int>(slices_.size());
    const double post = std::max(0.0, p - 0.5) * 2.0;
    for (int i = 0; i < n; ++i) {
      const double u = static_cast<double>(i) / static_cast<double>(n - 1) - 0.5;
      const double side = (u >= 0.0) ? 1.0 : -1.0;
      auto& sl = slices_[static_cast<std::size_t>(i)];
      sl.x = u * 0.36 + (summary_.fractured ? side * (0.015 + 0.11 * post) : 0.0);
      sl.y = summary_.fractured ? (-0.08 * post * post + 0.03 * post) : 0.0;
      sl.z = summary_.fractured ? (0.28 * post) : 0.0;
      sl.stress_mpa = summary_.stress_mpa * std::exp(-u * u * 18.0);
      sl.separated = summary_.fractured;
    }
  } else if (cfg_.test_type == VirtualTestType::ThreePointBend) {
    const double p = summary_.progress_01;
    const double defl_mm = p * 24.0;
    summary_.displacement_mm = defl_mm;
    // Flexural stress sigma_f = 3*F*L / (2*b*h^2)
    const double crit_p = (frac_strain_ < 0.03) ? 0.42 : 0.85;
    summary_.fractured = (p >= crit_p);
    summary_.stress_mpa = summary_.fractured ? 0.0 : (uts_eff * std::min(1.0, p / crit_p));
    summary_.force_kn = summary_.stress_mpa * 0.065;
    summary_.strain = defl_mm * 0.0045;
    summary_.status = summary_.fractured ? "MIDSPAN FLEXURAL FRACTURE" : "3-POINT FLEXURAL BENDING";

    const int n = static_cast<int>(slices_.size());
    for (int i = 0; i < n; ++i) {
      const double u = static_cast<double>(i) / static_cast<double>(n - 1) - 0.5;
      auto& sl = slices_[static_cast<std::size_t>(i)];
      const double arch = std::cos(u * 3.14159265);
      sl.x = u * 0.36 + (summary_.fractured ? ((u >= 0.0) ? 0.014 : -0.014) : 0.0);
      sl.y = -0.085 * std::min(p, crit_p) * arch - (summary_.fractured ? 0.04 * (1.0 - std::abs(u) * 2.0) : 0.0);
      sl.stress_mpa = summary_.stress_mpa * std::max(0.0, arch);
      sl.separated = summary_.fractured;
    }
  } else {  // Vickers Diamond Pyramid Indenter (ASTM E92)
    const double f_kgf = std::clamp(cfg_.load_param, 1.0, 100.0);
    const double hv = std::max(8.0, base_hv_ * th_fac);
    // Exact inverse of HV = 1.8543679 * F / d^2 -> d_mm = sqrt(1.8543679 * F / HV)
    const double d_mm = std::sqrt((1.8543679 * f_kgf) / hv);
    summary_.vickers_hv = analyticalVickersHv(f_kgf, d_mm);
    summary_.vickers_diag_um = d_mm * 1000.0;
    summary_.displacement_mm = (d_mm / 7.0) * summary_.progress_01;  // Vickers depth = d/7
    summary_.force_kn = f_kgf * 9.80665e-3 * summary_.progress_01;
    summary_.stress_mpa = summary_.vickers_hv * 9.80665 * summary_.progress_01;
    summary_.status = (summary_.progress_01 > 0.85) ? "VICKERS INDENT MEASURED (ASTM E92)" : "INDENTING 136-DEG DIAMOND";

    const int n = static_cast<int>(slices_.size());
    for (int i = 0; i < n; ++i) {
      const double u = static_cast<double>(i) / static_cast<double>(n - 1) - 0.5;
      auto& sl = slices_[static_cast<std::size_t>(i)];
      const double indent = std::exp(-u * u * 65.0) * 0.018 * summary_.progress_01;
      sl.y = -0.02 - indent;
      sl.stress_mpa = summary_.stress_mpa * std::exp(-u * u * 35.0);
    }
  }

  return summary_;
}

std::string VirtualMaterialLabSolver::statusJson() const {
  char buf[768];
  std::snprintf(
      buf,
      sizeof(buf),
      "{\"test\":\"%s\",\"material\":\"%s\",\"temp_c\":%.1f,\"progress_01\":%.3f,"
      "\"strain\":%.4f,\"stress_mpa\":%.1f,\"force_kn\":%.2f,\"displacement_mm\":%.2f,"
      "\"necking_ratio\":%.3f,\"absorbed_energy_j\":%.1f,\"vickers_hv\":%.1f,"
      "\"vickers_diag_um\":%.1f,\"yield_mpa\":%.1f,\"uts_mpa\":%.1f,\"youngs_gpa\":%.1f,"
      "\"fractured\":%s,\"status\":\"%s\"}",
      virtualTestTypeName(cfg_.test_type),
      cfg_.material_name.c_str(),
      cfg_.test_temp_c,
      summary_.progress_01,
      summary_.strain,
      summary_.stress_mpa,
      summary_.force_kn,
      summary_.displacement_mm,
      summary_.necking_ratio,
      summary_.absorbed_energy_j,
      summary_.vickers_hv,
      summary_.vickers_diag_um,
      summary_.yield_mpa,
      summary_.uts_mpa,
      summary_.youngs_gpa,
      summary_.fractured ? "true" : "false",
      summary_.status.c_str());
  return std::string(buf);
}

std::string VirtualMaterialLabSolver::exportCalibratedMaterialJson() const {
  char buf[640];
  std::snprintf(
      buf,
      sizeof(buf),
      "{\"schema\":\"ms-calibrated-material-6.0\",\"material\":\"%s\",\"test_standard\":\"%s\","
      "\"youngs_modulus_gpa\":%.2f,\"johnson_cook\":{\"A_mpa\":%.1f,\"B_mpa\":%.1f,\"n\":%.3f,"
      "\"C\":%.4f,\"T_melt_c\":%.1f},\"considere_necking_strain\":%.3f,\"fracture_strain\":%.3f,"
      "\"charpy_dbtt_c\":%.1f,\"vickers_hv\":%.1f}",
      cfg_.material_name.c_str(),
      virtualTestTypeName(cfg_.test_type),
      youngs_gpa_,
      jc_a_mpa_,
      jc_b_mpa_,
      jc_n_,
      jc_c_,
      melt_c_,
      analyticalConsidereStrain(jc_n_),
      frac_strain_,
      dbtt_c_,
      base_hv_);
  return std::string(buf);
}

}  // namespace ms
