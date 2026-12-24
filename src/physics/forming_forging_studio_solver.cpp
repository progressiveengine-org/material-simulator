// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/forming_forging_studio_solver.h"

#include <algorithm>
#include <cmath>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;

double clampVal(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));
}

double hashVal(int s) {
  const double v = std::sin(static_cast<double>(s) * 19.19 + 41.7) * 43758.5453;
  return (v - std::floor(v)) * 2.0 - 1.0;
}
}  // namespace

FormingSpecimenPreset parseFormingSpecimenPreset(std::string_view name) noexcept {
  if (name == "bearing_crush" || name == "bearing") return FormingSpecimenPreset::BearingCrush;
  if (name == "tempered_glass_explode" || name == "tempered_glass") return FormingSpecimenPreset::TemperedGlassExplode;
  if (name == "paper_stack_shear" || name == "paper_stack") return FormingSpecimenPreset::PaperStackShear;
  if (name == "hot_forging" || name == "forging") return FormingSpecimenPreset::HotForgingFlash;
  if (name == "extrusion_die" || name == "extrusion") return FormingSpecimenPreset::AluminumExtrusionDie;
  if (name == "vacuum_thermoform" || name == "vacuum") return FormingSpecimenPreset::VacuumThermoform;
  if (name == "hpdc_v2" || name == "hpdc_warp") return FormingSpecimenPreset::HpdcShrinkageWarp;
  return FormingSpecimenPreset::HoneycombAlCrush;
}

FormingForgingStudioSolver::FormingForgingStudioSolver(const FormingStudioConfig& cfg) : cfg_(cfg) {
  reset();
}

void FormingForgingStudioSolver::configure(const FormingStudioConfig& cfg) {
  cfg_ = cfg;
  reset();
}

void FormingForgingStudioSolver::reset() {
  time_s_ = 0.0;
  summary_ = {};
  cells_.clear();
  initial_h_ = 0.16;
  platen_y_ = initial_h_;

  // Build 4x4x4 = 64 3D specimen / process cells
  const double t0 = (cfg_.preset == FormingSpecimenPreset::HotForgingFlash)
      ? (1050.0 + 273.15)
      : ((cfg_.preset == FormingSpecimenPreset::VacuumThermoform)
             ? (165.0 + 273.15)
             : ((cfg_.preset == FormingSpecimenPreset::HpdcShrinkageWarp) ? (675.0 + 273.15) : (20.0 + 273.15)));
  for (int iy = 0; iy < 4; ++iy) {
    for (int iz = 0; iz < 4; ++iz) {
      for (int ix = 0; ix < 4; ++ix) {
        FormingCell3D c{};
        c.x = (static_cast<double>(ix) - 1.5) * 0.042;
        c.y = (static_cast<double>(iy) + 0.5) * 0.040;
        c.z = (static_cast<double>(iz) - 1.5) * 0.042;
        c.sx = 0.036; c.sy = 0.036; c.sz = 0.036;
        c.temp_k = t0;
        cells_.push_back(c);
      }
    }
  }
  (void)step(0.05);
}

FormingStudioSummary FormingForgingStudioSolver::step(double dt_s) {
  const double dt = clampVal(dt_s, 0.005, 0.06);
  time_s_ += dt;
  const double max_t = clampVal(cfg_.press_tonnage_limit_t, 20.0, 2500.0);
  const double spd = clampVal(cfg_.speed_or_ratio, 2.0, 120.0) * 1.0e-3;

  if (!summary_.stalled_at_limit && !summary_.catastrophic_shatter) {
    platen_y_ = std::max(0.028, platen_y_ - spd * dt * 1.8);
  }
  const double eps = clampVal((initial_h_ - platen_y_) / initial_h_, 0.0, 0.82);

  double stress_mpa = 0.0;
  double plateau_mpa = 0.0;
  double area_m2 = 0.025;
  int shattered = 0;
  bool explode = false;
  double max_thin = 0.0;
  double niyama_poro = 0.0;
  double warp_mm = 0.0;

  switch (cfg_.preset) {
    case FormingSpecimenPreset::HoneycombAlCrush: {
      // Gibson-Ashby aluminum hexagonal honeycomb (rho*/rho_s = 0.08, sigma_ys = 276 MPa)
      // Out-of-plane progressive plastic buckling plateau sigma_pl = 6.6 * sigma_ys * (t/l)^(5/3)
      const double rel_rho = 0.08;
      plateau_mpa = 2.0 * 276.0 * std::pow(rel_rho, 1.5);  // ~12.5 MPa classic Al 5052 honeycomb plateau!
      if (eps < 0.04) stress_mpa = plateau_mpa * 1.35 * (eps / 0.04);
      else if (eps < 0.68) stress_mpa = plateau_mpa * (1.0 + 0.08 * std::sin(eps * 28.0));
      else stress_mpa = plateau_mpa * (1.0 + 25.0 * std::pow(eps - 0.68, 2.0));  // Densification lock-up!
      break;
    }
    case FormingSpecimenPreset::BearingCrush: {
      // AISI 52100 bearing steel (62 HRC, ~42 mm contact area = 0.0014 m^2): ~300t explosive brittle shatter at ~21% crush!
      area_m2 = 0.0014;
      stress_mpa = 2100.0 * std::min(1.0, eps / 0.20);
      explode = (eps >= 0.21);
      break;
    }
    case FormingSpecimenPreset::TemperedGlassExplode: {
      // Tempered glass block/edge-loaded specimen (area = 0.0018 m^2): ~143t total dicing explosion at ~9% strain!
      area_m2 = 0.0018;
      stress_mpa = 780.0 * std::min(1.0, eps / 0.085);
      explode = (eps >= 0.09);
      break;
    }
    case FormingSpecimenPreset::PaperStackShear: {
      // Layered cellulose paper stack (140x140 mm = 0.020 m^2): exponential compaction -> ~271t 45 deg diagonal shear slip!
      area_m2 = 0.020;
      stress_mpa = 18.0 * (std::exp(3.8 * eps) - 1.0);
      explode = (eps >= 0.56);
      break;
    }
    case FormingSpecimenPreset::HotForgingFlash: {
      // 1050 C AISI 4340 hot forging flow stress (~95 MPa, 120x120 mm billet) with slab-method friction hill & flash extrusion
      area_m2 = 0.014;
      const double mu_die = 0.28;
      const double h_cur = std::max(0.03, platen_y_);
      stress_mpa = 95.0 * (1.0 + 0.5 * mu_die * (0.16 / h_cur)) * (1.0 + 0.25 * eps);
      break;
    }
    case FormingSpecimenPreset::AluminumExtrusionDie: {
      // Direct extrusion ram pressure (100 mm billet = 0.00785 m^2): p = Y * (0.8 + 1.5 * ln(R)) + container friction
      area_m2 = 0.00785;
      const double R = clampVal(cfg_.speed_or_ratio, 4.0, 45.0);
      const double flow_y = 68.0;  // Hot Al 6061 at 460 C [MPa]
      stress_mpa = flow_y * (0.8 + 1.5 * std::log(R)) * (1.15 - 0.15 * eps);
      plateau_mpa = stress_mpa;
      break;
    }
    case FormingSpecimenPreset::VacuumThermoform: {
      // Heated ABS sheet vacuum draw into deep cavity: biaxial stretch thinning at bottom corners
      stress_mpa = 12.5 * (1.0 + 1.8 * eps);
      max_thin = clampVal(eps * 68.0, 0.0, 62.0);
      warp_mm = 0.65 + 1.8 * eps;
      break;
    }
    case FormingSpecimenPreset::HpdcShrinkageWarp: {
      // HPDC 2.0: Niyama criterion G/sqrt(R) -> shrinkage porosity % & post-ejection thermal warpage
      const double p_inj = clampVal(max_t * 0.16, 20.0, 160.0);
      stress_mpa = p_inj;
      niyama_poro = clampVal(3.8 * std::exp(-p_inj / 55.0) + 0.15, 0.12, 4.5);
      warp_mm = clampVal(0.45 + 0.006 * (720.0 - clampVal(cfg_.process_temp_c, 150.0, 320.0)), 0.35, 3.2);
      break;
    }
  }

  const double force_tons = (stress_mpa * 1.0e6 * area_m2) / 9806.65;
  const bool stalled = (force_tons >= max_t);
  const double clamped_force = std::min(force_tons, max_t);

  // Update 3D cell kinematics (barrel expansion, honeycomb accordion fold, or brittle shatter explosion!)
  const double lateral_exp = 1.0 / std::sqrt(std::max(0.22, 1.0 - eps));
  for (std::size_t i = 0; i < cells_.size(); ++i) {
    auto& c = cells_[i];
    const int iy = static_cast<int>(i / 16);
    const int rem = static_cast<int>(i % 16);
    const int iz = rem / 4;
    const int ix = rem % 4;

    if (explode) {
      if (!c.detached) {
        c.detached = true;
        c.damage = 1.0;
        const double ang = std::atan2(c.z, c.x) + 0.35 * hashVal(static_cast<int>(i));
        const double spd_exp = 1.6 + 1.8 * std::abs(hashVal(static_cast<int>(i) + 77));
        c.vx = std::cos(ang) * spd_exp;
        c.vy = 0.4 + 1.2 * std::abs(hashVal(static_cast<int>(i) + 19));
        c.vz = std::sin(ang) * spd_exp;
      }
      c.vy -= 9.81 * dt;
      c.x += c.vx * dt;
      c.y = std::max(0.015, c.y + c.vy * dt);
      c.z += c.vz * dt;
      ++shattered;
    } else {
      const double y_frac = (static_cast<double>(iy) + 0.5) / 4.0;
      const double barrel = 1.0 + (lateral_exp - 1.0) * std::sin(kPi * y_frac);
      const double shear_x = (cfg_.preset == FormingSpecimenPreset::PaperStackShear) ? (eps * 0.06 * y_frac) : 0.0;
      c.x = (static_cast<double>(ix) - 1.5) * 0.042 * barrel + shear_x;
      c.y = y_frac * platen_y_;
      c.z = (static_cast<double>(iz) - 1.5) * 0.042 * barrel;
      c.sy = 0.036 * (1.0 - 0.72 * eps);
      c.sx = 0.036 * barrel;
      c.sz = 0.036 * barrel;
      c.stress_mpa = stress_mpa;
      c.thinning_pct = max_thin * y_frac;
      c.damage = clampVal(eps * 0.75, 0.0, 0.95);
    }
  }

  summary_.sim_time_s = time_s_;
  summary_.stroke_pct = eps * 100.0;
  summary_.force_tons = clamped_force;
  summary_.peak_stress_mpa = stress_mpa;
  summary_.plateau_stress_mpa = plateau_mpa;
  summary_.energy_absorbed_kj += clamped_force * 9.80665 * spd * dt;
  summary_.max_thinning_pct = max_thin;
  summary_.niyama_shrinkage_pct = niyama_poro;
  summary_.warpage_mm = warp_mm;
  summary_.shattered_cells = shattered;
  summary_.catastrophic_shatter = explode;
  summary_.stalled_at_limit = stalled;
  return summary_;
}

}  // namespace ms
