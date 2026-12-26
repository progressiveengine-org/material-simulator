// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/deep_armor_penetration_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iomanip>
#include <sstream>

namespace ms {
namespace {

constexpr double kPiD = 3.14159265358979323846;
constexpr double kAirRho = 1.225;
constexpr double kGravity = 9.81;
constexpr int kSlicesPerLayer = 14;

struct DeepLayerMatDefaults {
  double rho_kg_m3;
  double yield_gpa;
  double r_t_gpa;
  double c_sound_m_s;
  double melt_temp_k;
  double rha_eff_ke;
  double rha_eff_ce;
};

DeepLayerMatDefaults defaultsForLayerMat(DeepArmorLayerMat m) noexcept {
  switch (m) {
    case DeepArmorLayerMat::RhaSteel:
      return {7850.0, 0.95, 4.20, 5920.0, 1780.0, 1.00, 1.00};
    case DeepArmorLayerMat::HhaSteel:
      return {7850.0, 1.48, 5.40, 5900.0, 1760.0, 1.22, 1.08};
    case DeepArmorLayerMat::SicCeramic:
      return {3210.0, 4.30, 7.60, 11800.0, 2950.0, 1.75, 1.95};
    case DeepArmorLayerMat::B4cCeramic:
      return {2520.0, 4.90, 8.40, 13400.0, 2720.0, 1.95, 2.10};
    case DeepArmorLayerMat::NeraSandwich:
      return {4400.0, 0.78, 3.80, 4200.0, 1650.0, 1.28, 2.35};
    case DeepArmorLayerMat::EraExplosive:
      return {5600.0, 1.15, 4.50, 5200.0, 1720.0, 1.65, 3.80};
    case DeepArmorLayerMat::UhmwpeDyneema:
      return {970.0, 0.45, 2.10, 3600.0, 420.0, 0.92, 0.72};
    case DeepArmorLayerMat::KevlarSpallLiner:
      return {1440.0, 0.52, 1.80, 3200.0, 770.0, 0.60, 0.55};
    case DeepArmorLayerMat::BallisticClay:
      return {1520.0, 0.012, 0.045, 1450.0, 360.0, 0.05, 0.05};
    case DeepArmorLayerMat::AirGap:
      return {1.225, 0.0001, 0.0001, 343.0, 300.0, 0.02, 0.25};
  }
  return {7850.0, 0.95, 4.20, 5920.0, 1780.0, 1.00, 1.00};
}

}  // namespace

DeepArmorPreset parseDeepArmorPreset(std::string_view name) noexcept {
  if (name == "renault_ft17" || name == "renault_ft17_riveted" || name == "ft17") {
    return DeepArmorPreset::RenaultFt17Riveted;
  }
  if (name == "monolithic_rha" || name == "monolithic_rha_thick" || name == "rha") {
    return DeepArmorPreset::MonolithicRhaThick;
  }
  if (name == "body_armor_nij4" || name == "nij4" || name == "ceramic_body_armor_nij4") {
    return DeepArmorPreset::BodyArmorNij4Ceramic;
  }
  return DeepArmorPreset::ModernMbtChobhamEra;
}

DeepProjectileKind parseDeepProjectileKind(std::string_view name) noexcept {
  if (name == "heat_105_shaped" || name == "heat105" || name == "heat") {
    return DeepProjectileKind::Heat105Shaped;
  }
  if (name == "aphe_37_pak36" || name == "37mm_aphe" || name == "aphe37") {
    return DeepProjectileKind::Aphe37Pak36;
  }
  if (name == "apcbc_75_kwk40" || name == "75mm_apcbc" || name == "apcbc75") {
    return DeepProjectileKind::Apcbc75Kwk40;
  }
  if (name == "he_frag_125_hesh" || name == "hesh" || name == "he125") {
    return DeepProjectileKind::HeFrag125Hesh;
  }
  if (name == "rifle_762_m993" || name == "762_m993" || name == "m993") {
    return DeepProjectileKind::Rifle762M993Ap;
  }
  return DeepProjectileKind::Apfsds120Dm53;
}

const char* deepArmorPresetName(DeepArmorPreset preset) noexcept {
  switch (preset) {
    case DeepArmorPreset::ModernMbtChobhamEra: return "Modern MBT (ERA+HHA+SiC+NERA+RHA+Kevlar)";
    case DeepArmorPreset::RenaultFt17Riveted: return "Renault FT-17 (1918 Riveted 16 mm Hull)";
    case DeepArmorPreset::MonolithicRhaThick: return "Monolithic 180 mm RHA Steel Block";
    case DeepArmorPreset::BodyArmorNij4Ceramic: return "NIJ IV Ceramic (B4C+UHMWPE+Clay BFS)";
  }
  return "Modern MBT (ERA+HHA+SiC+NERA+RHA+Kevlar)";
}

const char* deepProjectileName(DeepProjectileKind proj) noexcept {
  switch (proj) {
    case DeepProjectileKind::Apfsds120Dm53: return "120 mm DM53/M829A4 APFSDS";
    case DeepProjectileKind::Heat105Shaped: return "105/125 mm HEAT Shaped-Charge Jet";
    case DeepProjectileKind::Aphe37Pak36: return "37 mm Pak 36 APHE (Bursting)";
    case DeepProjectileKind::Apcbc75Kwk40: return "75 mm KwK 40 APCBC";
    case DeepProjectileKind::HeFrag125Hesh: return "125 mm HE-FRAG / HESH (Scabbing)";
    case DeepProjectileKind::Rifle762M993Ap: return "7.62x51 mm M993 WC-Core AP";
  }
  return "120 mm DM53/M829A4 APFSDS";
}

const char* deepArmorLayerMatName(DeepArmorLayerMat mat) noexcept {
  switch (mat) {
    case DeepArmorLayerMat::RhaSteel: return "RHA Steel";
    case DeepArmorLayerMat::HhaSteel: return "HHA Faceplate";
    case DeepArmorLayerMat::SicCeramic: return "SiC Ceramic";
    case DeepArmorLayerMat::B4cCeramic: return "B4C Ceramic";
    case DeepArmorLayerMat::NeraSandwich: return "NERA Sandwich";
    case DeepArmorLayerMat::EraExplosive: return "Kontakt-5 ERA";
    case DeepArmorLayerMat::UhmwpeDyneema: return "UHMWPE Dyneema";
    case DeepArmorLayerMat::KevlarSpallLiner: return "Kevlar Spall Liner";
    case DeepArmorLayerMat::BallisticClay: return "Ballistic Clay Witness";
    case DeepArmorLayerMat::AirGap: return "Air Gap";
  }
  return "RHA Steel";
}

double DeepArmorPenetration3DSolver::analyticalTateHydrodynamicVelocity(
    double v_m_s, double rho_p, double rho_t, double y_p_pa, double r_t_pa) noexcept {
  if (v_m_s <= 1.0 || rho_p <= 1.0 || rho_t <= 0.1) return 0.0;
  // Minimum threshold: 0.5 * rho_p * v^2 + Y_p > R_t
  if (0.5 * rho_p * v_m_s * v_m_s + y_p_pa <= r_t_pa) return 0.0;
  const double delta = r_t_pa - y_p_pa;
  const double drho = rho_p - rho_t;
  if (std::abs(drho) < 1e-3 * rho_p) {
    const double u = 0.5 * v_m_s - delta / std::max(1.0, rho_p * v_m_s);
    return std::clamp(u, 0.0, v_m_s);
  }
  const double disc = rho_p * rho_t * v_m_s * v_m_s + 2.0 * drho * delta;
  if (disc <= 0.0) return 0.0;
  const double u = (rho_p * v_m_s - std::sqrt(disc)) / drho;
  return std::clamp(u, 0.0, v_m_s);
}

double DeepArmorPenetration3DSolver::analyticalLanzOdermattMm(
    double l_rod_mm, double d_rod_mm, double rho_p, double v_m_s, double obliquity_deg, double bhn_t) noexcept {
  const double l = std::max(8.0, l_rod_mm);
  const double d = std::max(3.0, d_rod_mm);
  const double ld = std::clamp(l / d, 2.0, 40.0);
  const double rp = std::clamp(rho_p, 7000.0, 20000.0);
  const double v_km = std::clamp(v_m_s * 1e-3, 0.20, 3.5);
  const double theta = std::clamp(obliquity_deg, 0.0, 72.0) * (kPiD / 180.0);
  const double cos_m = std::pow(std::max(0.25, std::cos(theta)), 0.775);
  const double f_ld = std::tanh(0.283 + 0.0656 * ld);
  const double uts_mpa = std::clamp(bhn_t, 180.0, 620.0) * 3.35;
  const double c_sq = (0.55 + 0.00055 * uts_mpa) * (17600.0 / rp);
  const double p_over_l = 0.921 * f_ld * std::sqrt(rp / 7850.0) * std::exp(-c_sq / (v_km * v_km));
  return std::max(0.0, l * p_over_l * cos_m);
}

double DeepArmorPenetration3DSolver::analyticalBirkhoffJetVelocity(
    double v_collapse_m_s, double half_angle_deg) noexcept {
  const double beta = std::clamp(half_angle_deg, 5.0, 75.0) * (kPiD / 180.0);
  return std::max(0.0, v_collapse_m_s) * std::cos(0.5 * beta) / std::max(0.05, std::sin(0.5 * beta));
}

double DeepArmorPenetration3DSolver::analyticalHopkinsonSpallThicknessMm(
    double pulse_len_mm, double sigma_spall_gpa, double sigma_peak_gpa) noexcept {
  if (sigma_peak_gpa <= sigma_spall_gpa || pulse_len_mm <= 0.0) return 0.0;
  return 0.5 * pulse_len_mm * (sigma_spall_gpa / std::max(0.1, sigma_peak_gpa));
}

double DeepArmorPenetration3DSolver::analyticalRechtIpsonResidualMs(
    double v_imp_m_s, double v_bl_m_s, double mass_ratio_a) noexcept {
  if (v_imp_m_s <= v_bl_m_s) return 0.0;
  const double a = std::clamp(mass_ratio_a, 0.25, 1.0);
  return a * std::sqrt(std::max(0.0, v_imp_m_s * v_imp_m_s - v_bl_m_s * v_bl_m_s));
}

void DeepArmorPenetration3DSolver::worldToPlateLocal(
    double x, double y, double z, double& u, double& v, double& w) const noexcept {
  u = x * cos_ob_ - y * sin_ob_;
  v = x * sin_ob_ + y * cos_ob_;
  w = z;
}

void DeepArmorPenetration3DSolver::plateLocalToWorld(
    double u, double v, double w, double& x, double& y, double& z) const noexcept {
  x = u * cos_ob_ + v * sin_ob_;
  y = -u * sin_ob_ + v * cos_ob_;
  z = w;
}

double DeepArmorPenetration3DSolver::nextRand() noexcept {
  rng_ = rng_ * 1664525u + 1013904223u;
  return static_cast<double>(rng_ & 0x00ffffffu) / static_cast<double>(0x01000000u);
}

DeepArmorPenetration3DSolver::DeepArmorPenetration3DSolver(const DeepArmorPenetrationConfig& cfg) {
  configure(cfg);
}

void DeepArmorPenetration3DSolver::configure(const DeepArmorPenetrationConfig& cfg) {
  cfg_ = cfg;
  cfg_.obliquity_deg = std::clamp(cfg_.obliquity_deg, 0.0, 68.0);
  cfg_.velocity_scale = std::clamp(cfg_.velocity_scale, 0.50, 1.50);
  cfg_.time_scale_us_per_s = std::clamp(cfg_.time_scale_us_per_s, 25.0, 600.0);
  armIntact();
}

void DeepArmorPenetration3DSolver::setLiveParams(
    double obliquity_deg, double velocity_scale, double time_scale_us_per_s, bool cutaway_mode) {
  const bool geo_changed = std::abs(obliquity_deg - cfg_.obliquity_deg) > 0.25 ||
                           std::abs(velocity_scale - cfg_.velocity_scale) > 0.015;
  cfg_.obliquity_deg = std::clamp(obliquity_deg, 0.0, 68.0);
  cfg_.velocity_scale = std::clamp(velocity_scale, 0.50, 1.50);
  cfg_.time_scale_us_per_s = std::clamp(time_scale_us_per_s, 25.0, 600.0);
  cfg_.cutaway_mode = cutaway_mode;
  if (geo_changed && !summary_.impacted) {
    armIntact();
  }
}

void DeepArmorPenetration3DSolver::initArmorStack() {
  layers_.clear();
  auto addLayer = [&](DeepArmorLayerMat mat, double th_mm) {
    const auto d = defaultsForLayerMat(mat);
    DeepArmorLayerState ly{};
    ly.material = mat;
    ly.thickness_m = th_mm * 1e-3;
    ly.u0_m = layers_.empty() ? 0.0 : (layers_.back().u0_m + layers_.back().thickness_m);
    ly.rho_kg_m3 = d.rho_kg_m3;
    ly.yield_gpa = d.yield_gpa;
    ly.r_t_gpa = d.r_t_gpa;
    ly.c_sound_m_s = d.c_sound_m_s;
    ly.melt_temp_k = d.melt_temp_k;
    ly.rha_eff_ke = d.rha_eff_ke;
    ly.rha_eff_ce = d.rha_eff_ce;
    ly.slices.resize(static_cast<std::size_t>(kSlicesPerLayer + 1));
    for (int i = 0; i <= kSlicesPerLayer; ++i) {
      ly.slices[static_cast<std::size_t>(i)].u_local_m =
          ly.thickness_m * static_cast<double>(i) / static_cast<double>(kSlicesPerLayer);
    }
    layers_.push_back(std::move(ly));
  };

  switch (cfg_.armor) {
    case DeepArmorPreset::ModernMbtChobhamEra:
      addLayer(DeepArmorLayerMat::EraExplosive, 42.0);
      addLayer(DeepArmorLayerMat::AirGap, 32.0);
      addLayer(DeepArmorLayerMat::HhaSteel, 34.0);
      addLayer(DeepArmorLayerMat::SicCeramic, 64.0);
      addLayer(DeepArmorLayerMat::NeraSandwich, 68.0);
      addLayer(DeepArmorLayerMat::RhaSteel, 148.0);
      addLayer(DeepArmorLayerMat::KevlarSpallLiner, 16.0);
      break;
    case DeepArmorPreset::RenaultFt17Riveted:
      // Authentic 1918 16 mm Krupp medium-hard hull plate + 18 mm riveted interior structural rail air gap + 8 mm inner rib
      addLayer(DeepArmorLayerMat::RhaSteel, 16.0);
      addLayer(DeepArmorLayerMat::AirGap, 18.0);
      addLayer(DeepArmorLayerMat::RhaSteel, 8.0);
      // Adjust base yield slightly lower for 1918 WWI BHN 280 steel
      layers_[0].yield_gpa = 0.78;
      layers_[0].r_t_gpa = 3.45;
      layers_[2].yield_gpa = 0.58;
      layers_[2].r_t_gpa = 2.65;
      break;
    case DeepArmorPreset::MonolithicRhaThick:
      addLayer(DeepArmorLayerMat::RhaSteel, 180.0);
      break;
    case DeepArmorPreset::BodyArmorNij4Ceramic:
      addLayer(DeepArmorLayerMat::B4cCeramic, 12.0);
      addLayer(DeepArmorLayerMat::UhmwpeDyneema, 22.0);
      addLayer(DeepArmorLayerMat::BallisticClay, 95.0);
      break;
  }
  stack_end_u_m_ = layers_.empty() ? 0.1 : (layers_.back().u0_m + layers_.back().thickness_m);
}

void DeepArmorPenetration3DSolver::initProjectileProps() {
  is_eroding_rod_ = false;
  is_shaped_charge_ = false;
  is_he_hesh_ = false;
  has_aphe_fuze_ = false;
  switch (cfg_.projectile) {
    case DeepProjectileKind::Apfsds120Dm53:
      proj_rho_ = 18600.0;
      proj_yp_pa_ = 1.65e9;
      proj_mass_kg_ = 4.60;
      proj_len_0_m_ = 0.640;
      proj_diam_m_ = 0.024;
      proj_v0_m_s_ = 1750.0;
      is_eroding_rod_ = true;
      break;
    case DeepProjectileKind::Heat105Shaped:
      proj_rho_ = 8960.0;
      proj_yp_pa_ = 0.25e9;
      proj_mass_kg_ = 0.42;  // Coherent copper jet mass
      proj_len_0_m_ = 0.440;
      proj_diam_m_ = 0.015;
      proj_v0_m_s_ = 8400.0;
      is_eroding_rod_ = true;
      is_shaped_charge_ = true;
      break;
    case DeepProjectileKind::Aphe37Pak36:
      proj_rho_ = 7850.0;
      proj_yp_pa_ = 1.35e9;
      proj_mass_kg_ = 0.685;
      proj_len_0_m_ = 0.118;
      proj_diam_m_ = 0.037;
      proj_v0_m_s_ = 760.0;
      has_aphe_fuze_ = true;
      break;
    case DeepProjectileKind::Apcbc75Kwk40:
      proj_rho_ = 7850.0;
      proj_yp_pa_ = 1.45e9;
      proj_mass_kg_ = 6.80;
      proj_len_0_m_ = 0.245;
      proj_diam_m_ = 0.075;
      proj_v0_m_s_ = 750.0;
      break;
    case DeepProjectileKind::HeFrag125Hesh:
      proj_rho_ = 7850.0;
      proj_yp_pa_ = 0.90e9;
      proj_mass_kg_ = 23.0;
      proj_len_0_m_ = 0.360;
      proj_diam_m_ = 0.125;
      proj_v0_m_s_ = 850.0;
      is_he_hesh_ = true;
      break;
    case DeepProjectileKind::Rifle762M993Ap:
      proj_rho_ = 15200.0;  // Tungsten carbide core
      proj_yp_pa_ = 3.20e9;
      proj_mass_kg_ = 0.0082;
      proj_len_0_m_ = 0.032;
      proj_diam_m_ = 0.00762;
      proj_v0_m_s_ = 930.0;
      break;
  }
  proj_v0_m_s_ *= cfg_.velocity_scale;
  proj_v_m_s_ = proj_v0_m_s_;
  proj_len_m_ = proj_len_0_m_;
}

void DeepArmorPenetration3DSolver::initRivets() {
  rivets_.clear();
  if (cfg_.armor != DeepArmorPreset::RenaultFt17Riveted) return;
  const double u_back = layers_[0].thickness_m + 0.003;
  // 24 authentic forged 1918 steel rivets in upper/lower/middle framing rows along cutaway & front halves
  const double v_rows[4] = {-0.26, -0.10, +0.10, +0.26};
  const double w_cols[6] = {-0.27, -0.17, -0.07, +0.07, +0.17, +0.27};
  for (int r = 0; r < 4; ++r) {
    for (int c = 0; c < 6; ++c) {
      DeepArmorRivet3D rv{};
      rv.v_local_m = v_rows[r];
      rv.w_local_m = w_cols[c];
      plateLocalToWorld(u_back, rv.v_local_m, rv.w_local_m, rv.x, rv.y, rv.z);
      rivets_.push_back(rv);
    }
  }
}

void DeepArmorPenetration3DSolver::armIntact() {
  rng_ = 0x97a4f31du;
  time_us_ = 0.0;
  impact_time_us_ = -1.0;
  exit_time_us_ = -1.0;
  jet_coherence_ = 1.0;
  dwell_rem_us_ = 0.0;
  max_u_reached_m_ = 0.0;
  shear_plug_ejected_ = false;
  back_spall_emitted_ = false;
  last_spark_us_ = -100.0;

  const double rad = cfg_.obliquity_deg * (kPiD / 180.0);
  cos_ob_ = std::cos(rad);
  sin_ob_ = std::sin(rad);

  initArmorStack();
  initProjectileProps();
  initRivets();
  debris_.clear();
  sparks_.clear();
  witness_marks_.clear();

  // Position projectile nose nicely to the left so approach is crisp & hits in ~22..85 us!
  const double approach_m = is_shaped_charge_ ? 0.22 : (is_eroding_rod_ ? 0.10 : 0.065);
  proj_x_m_ = -approach_m;
  proj_y_m_ = 0.0;
  proj_dir_x_ = 1.0;
  proj_dir_y_ = 0.0;

  // Compute total equivalent RHA & analytical reference penetration
  const double inv_cos = 1.0 / std::max(0.32, cos_ob_);
  double rha_eq_mm = 0.0;
  double total_dwell = 0.0;
  for (const auto& ly : layers_) {
    const double th_mm = ly.thickness_m * 1e3;
    const double los_mm = th_mm * inv_cos;
    rha_eq_mm += los_mm * (is_shaped_charge_ ? ly.rha_eff_ce : ly.rha_eff_ke);
    if (ly.material == DeepArmorLayerMat::SicCeramic || ly.material == DeepArmorLayerMat::B4cCeramic) {
      const double t_wave = (2.0 * ly.thickness_m) / ly.c_sound_m_s;
      const double f = std::clamp(1.75 * std::exp(-std::max(0.0, proj_v0_m_s_ - 900.0) / 1450.0), 0.38, 3.0);
      total_dwell += t_wave * f * 1e6;
    }
  }

  double pred_pen = 0.0;
  if (is_shaped_charge_) {
    pred_pen = 520.0 * std::pow(proj_v0_m_s_ / 8400.0, 0.9);
  } else if (is_eroding_rod_) {
    pred_pen = analyticalLanzOdermattMm(
        proj_len_0_m_ * 1e3, proj_diam_m_ * 1e3, proj_rho_, proj_v0_m_s_, cfg_.obliquity_deg, 300.0);
  } else if (is_he_hesh_) {
    pred_pen = 36.0;  // Direct blast cratering; real damage is rear Hopkinson spalling!
  } else {
    // Classic De Marre steel AP scaling in SI meters: e = d * (m*v^2 / (K_si^2 * d^3))^(1/1.4)
    const double d = std::max(0.005, proj_diam_m_);
    const double k_dm = (cfg_.projectile == DeepProjectileKind::Rifle762M993Ap) ? 54000.0 : 72000.0;
    const double num = proj_mass_kg_ * proj_v0_m_s_ * proj_v0_m_s_;
    const double den = k_dm * k_dm * d * d * d;
    pred_pen = d * std::pow(std::max(1.0, num / den), 1.0 / 1.4) * 1e3;
  }

  // Witness bulkhead placed cleanly behind the tilted armor stack for crisp spall-cone capture
  const double back_corner_x = stack_end_u_m_ * cos_ob_ + plateHalfHeightM() * sin_ob_;
  const double witness_x = std::max(0.46, back_corner_x + 0.22);

  summary_ = {};
  summary_.impact_vel_m_s = proj_v0_m_s_;
  summary_.current_vel_m_s = proj_v_m_s_;
  summary_.proj_len_initial_mm = proj_len_0_m_ * 1e3;
  summary_.proj_len_current_mm = proj_len_m_ * 1e3;
  summary_.proj_diam_mm = proj_diam_m_ * 1e3;
  summary_.proj_tip_x_m = proj_x_m_;
  summary_.proj_tip_y_m = proj_y_m_;
  summary_.proj_dir_x = proj_dir_x_;
  summary_.proj_dir_y = proj_dir_y_;
  summary_.total_stack_thickness_mm = stack_end_u_m_ * 1e3;
  summary_.total_rha_equiv_mm = rha_eq_mm;
  summary_.predicted_rha_pen_mm = pred_pen;
  summary_.ceramic_dwell_us = total_dwell;
  summary_.witness_x_m = witness_x;
  summary_.outcome = "ARMED";
}

void DeepArmorPenetration3DSolver::fire() {
  if (summary_.impacted || summary_.stopped || summary_.ricocheted || summary_.perforated) {
    armIntact();
  }
  summary_.fired = true;
  summary_.outcome = "IN FLIGHT";
}

void DeepArmorPenetration3DSolver::carveBoreAt(
    double u_m, double v_m, double radius_m, double temp_k, double damage_inc) {
  for (auto& ly : layers_) {
    if (ly.material == DeepArmorLayerMat::AirGap) continue;
    const double u_end = ly.u0_m + ly.thickness_m;
    if (u_m < ly.u0_m - 0.012 || u_m > u_end + 0.012) continue;

    // Update entry lip & exit bulge continuously
    if (u_m >= ly.u0_m && u_m <= ly.u0_m + 0.032) {
      const double target_lip = std::clamp(radius_m * 0.72, 0.004, 0.028);
      ly.entry_lip_m = std::max(ly.entry_lip_m, target_lip);
    }
    if (u_m >= ly.u0_m + ly.thickness_m * 0.45) {
      const double frac = std::clamp((u_m - (ly.u0_m + ly.thickness_m * 0.45)) / std::max(0.006, ly.thickness_m * 0.55), 0.0, 1.0);
      const double scale = (ly.material == DeepArmorLayerMat::UhmwpeDyneema || ly.material == DeepArmorLayerMat::BallisticClay)
                               ? 1.55
                               : 0.75;
      ly.exit_bulge_m = std::max(ly.exit_bulge_m, std::clamp(radius_m * scale * frac, 0.003, 0.042));
    }
    if (ly.material == DeepArmorLayerMat::SicCeramic || ly.material == DeepArmorLayerMat::B4cCeramic) {
      const double depth_in = std::clamp(u_m - ly.u0_m, 0.0, ly.thickness_m);
      // 65 deg Hertzian ceramic comminution cone: r_cone = r_impact + depth * tan(62 deg)
      ly.ceramic_cone_r_m = std::max(ly.ceramic_cone_r_m, radius_m + depth_in * 1.65);
    }
    if (ly.material == DeepArmorLayerMat::NeraSandwich) {
      ly.nera_bulge_m = std::max(ly.nera_bulge_m, std::clamp(radius_m * 1.25, 0.010, 0.036));
    }

    const double kernel_w = std::max(0.004, ly.thickness_m / static_cast<double>(kSlicesPerLayer) * 1.45);
    for (auto& sl : ly.slices) {
      const double u_abs = ly.u0_m + sl.u_local_m;
      const double du = std::abs(u_abs - u_m);
      if (du <= kernel_w) {
        const double w = 1.0 - (du / kernel_w);
        const double r_eff = radius_m * (0.78 + 0.22 * w);
        if (r_eff > sl.radius_m) {
          sl.radius_m = r_eff;
          sl.center_v_m = v_m;
        }
        sl.wall_temp_k = std::max(sl.wall_temp_k, temp_k * (0.65 + 0.35 * w));
        sl.damage_01 = std::min(1.0, sl.damage_01 + damage_inc * w);
        sl.stress_01 = std::max(sl.stress_01, 0.85 * w);
        ly.max_damage_01 = std::max(ly.max_damage_01, sl.damage_01);
        ly.peak_temp_k = std::max(ly.peak_temp_k, sl.wall_temp_k);
      }
    }
    if (u_m >= u_end - 0.002) {
      ly.perforated = true;
    }
  }
}

void DeepArmorPenetration3DSolver::spawnSpallCone(
    double x, double y, double z, double base_speed, int count, int kind, double temp_k, double cone_half_rad) {
  for (int i = 0; i < count && debris_.size() < 200u; ++i) {
    const double u1 = nextRand();
    const double u2 = nextRand();
    const double ang = cone_half_rad * std::sqrt(u1);
    const double phi = 2.0 * kPiD * u2;
    const double spd = base_speed * (0.42 + 0.78 * nextRand());

    // Build orthonormal basis around projectile forward direction
    const double dx = proj_dir_x_;
    const double dy = proj_dir_y_;
    const double px = -dy;
    const double py = dx;

    const double ca = std::cos(ang);
    const double sa = std::sin(ang);
    DeepPenetrationDebris3D d{};
    d.x = x + (nextRand() - 0.5) * 0.014;
    d.y = y + (nextRand() - 0.5) * 0.018;
    d.z = z + (cfg_.cutaway_mode ? -0.008 - 0.016 * nextRand() : (nextRand() - 0.5) * 0.018);
    d.vx = spd * (dx * ca + px * sa * std::cos(phi));
    d.vy = spd * (dy * ca + py * sa * std::cos(phi));
    d.vz = spd * sa * std::sin(phi);
    if (cfg_.cutaway_mode && d.vz > 0.15 * spd) d.vz = -std::abs(d.vz) * 0.65;  // Keep cone crisp in cutaway view!
    d.wx = (nextRand() - 0.5) * 320.0;
    d.wy = (nextRand() - 0.5) * 320.0;
    d.wz = (nextRand() - 0.5) * 320.0;
    const double sz = (kind == 4) ? (0.010 + 0.012 * nextRand()) : (0.008 + 0.012 * nextRand());
    d.sx = sz * (0.8 + 0.8 * nextRand());
    d.sy = sz * (0.5 + 0.6 * nextRand());
    d.sz = sz * (0.7 + 0.7 * nextRand());
    d.mass_kg = 7850.0 * d.sx * d.sy * d.sz;
    d.temp_k = temp_k * (0.72 + 0.35 * nextRand());
    d.color_hex = (kind == 1) ? 0x334155u : ((d.temp_k > 1350.0) ? 0xfef08au : 0xf97316u);
    d.kind = kind;
    d.active = true;
    debris_.push_back(d);
  }
  summary_.spall_fragments = static_cast<int>(debris_.size());
}

void DeepArmorPenetration3DSolver::spawnFrontEjecta(
    double x, double y, double z, double speed, int count, int kind, double temp_k) {
  // Backward splash along outward face normal (-cos_ob_, +sin_ob_, 0)
  const double nx = -cos_ob_;
  const double ny = sin_ob_;
  const double tx = sin_ob_;
  const double ty = cos_ob_;
  for (int i = 0; i < count && debris_.size() < 200u; ++i) {
    const double cone = 0.25 + 0.85 * nextRand();
    const double phi = 2.0 * kPiD * nextRand();
    const double spd = speed * (0.35 + 0.75 * nextRand());
    DeepPenetrationDebris3D d{};
    d.x = x + nx * 0.008;
    d.y = y + ny * 0.008 + (nextRand() - 0.5) * 0.02;
    d.z = z + (cfg_.cutaway_mode ? -0.006 - 0.014 * nextRand() : (nextRand() - 0.5) * 0.018);
    d.vx = spd * (nx * std::cos(cone) + tx * std::sin(cone) * std::cos(phi));
    d.vy = spd * (ny * std::cos(cone) + ty * std::sin(cone) * std::cos(phi));
    d.vz = spd * std::sin(cone) * std::sin(phi);
    if (cfg_.cutaway_mode && d.vz > 0.1 * spd) d.vz = -std::abs(d.vz) * 0.6;
    d.wx = (nextRand() - 0.5) * 260.0;
    d.wy = (nextRand() - 0.5) * 260.0;
    d.wz = (nextRand() - 0.5) * 260.0;
    const double sz = (kind == 1) ? (0.012 + 0.014 * nextRand()) : (0.008 + 0.010 * nextRand());
    d.sx = sz;
    d.sy = sz * 0.72;
    d.sz = sz * 0.85;
    d.mass_kg = (kind == 1 ? 3210.0 : 7850.0) * d.sx * d.sy * d.sz;
    d.temp_k = temp_k * (0.75 + 0.30 * nextRand());
    d.color_hex = (kind == 1) ? ((i % 2 == 0) ? 0x334155u : 0x1e293bu) : 0xfb923cu;
    d.kind = kind;
    d.active = true;
    debris_.push_back(d);
  }
  summary_.spall_fragments = static_cast<int>(debris_.size());
}

void DeepArmorPenetration3DSolver::spawnSparks(
    double x, double y, double z, double dir_x, double dir_y, double speed, int count, double temp_k) {
  for (int i = 0; i < count; ++i) {
    if (sparks_.size() >= 220u) {
      // Recycle oldest inactive spark
      bool placed = false;
      for (auto& sp : sparks_) {
        if (!sp.active) {
          const double a = (nextRand() - 0.5) * 1.4;
          const double ca = std::cos(a), sa = std::sin(a);
          const double spd = speed * (0.35 + 0.85 * nextRand());
          sp.x = x; sp.y = y; sp.z = z + (nextRand() - 0.5) * 0.016;
          sp.vx = spd * (dir_x * ca - dir_y * sa);
          sp.vy = spd * (dir_x * sa + dir_y * ca);
          sp.vz = (nextRand() - 0.5) * spd * 0.55;
          sp.temp_k = temp_k * (0.8 + 0.3 * nextRand());
          sp.age_us = 0.0;
          sp.life_us = 90.0 + 160.0 * nextRand();
          sp.active = true;
          placed = true;
          break;
        }
      }
      if (!placed) break;
      continue;
    }
    const double a = (nextRand() - 0.5) * 1.4;
    const double ca = std::cos(a), sa = std::sin(a);
    const double spd = speed * (0.35 + 0.85 * nextRand());
    DeepPenetrationSpark3D sp{};
    sp.x = x;
    sp.y = y;
    sp.z = z + (nextRand() - 0.5) * 0.016;
    sp.vx = spd * (dir_x * ca - dir_y * sa);
    sp.vy = spd * (dir_x * sa + dir_y * ca);
    sp.vz = (nextRand() - 0.5) * spd * 0.55;
    sp.temp_k = temp_k * (0.8 + 0.3 * nextRand());
    sp.age_us = 0.0;
    sp.life_us = 90.0 + 160.0 * nextRand();
    sp.active = true;
    sparks_.push_back(sp);
  }
}

void DeepArmorPenetration3DSolver::triggerEraDetonation(DeepArmorLayerState& layer) {
  if (layer.era_detonated) return;
  layer.era_detonated = true;
  layer.era_det_time_us = time_us_;
  summary_.era_detonated = true;
  summary_.flash_intensity_01 = 1.0;

  // Kontakt-5 heavy ERA disrupts ~72% of a single shaped-charge jet and ~24% of an APFSDS long rod!
  if (is_shaped_charge_) {
    jet_coherence_ *= 0.28;
    proj_len_m_ *= 0.45;
  } else if (is_eroding_rod_) {
    jet_coherence_ *= 0.78;
    proj_len_m_ *= 0.80;
  }

  // Launch 2 heavy rectangular 3D ERA steel flyer plates violently outward along (-cos_ob, +sin_ob)!
  double ex = 0.0, ey = 0.0, ez = 0.0;
  plateLocalToWorld(layer.u0_m + 0.008, 0.0, -0.09, ex, ey, ez);
  for (int k = 0; k < 2; ++k) {
    DeepPenetrationDebris3D fp{};
    fp.x = ex - cos_ob_ * 0.015;
    fp.y = ey + (k == 0 ? 0.07 : -0.07);
    fp.z = -0.10 - 0.06 * k;
    const double spd = 1150.0 + 250.0 * k;
    fp.vx = -cos_ob_ * spd + (k == 0 ? 180.0 : -140.0);
    fp.vy = sin_ob_ * spd + (k == 0 ? 420.0 : -340.0);
    fp.vz = -180.0 - 90.0 * k;
    fp.wx = 65.0;
    fp.wy = -80.0;
    fp.wz = (k == 0 ? 140.0 : -140.0);
    fp.sx = 0.014;
    fp.sy = 0.145;
    fp.sz = 0.135;
    fp.mass_kg = 2.15;
    fp.temp_k = 1350.0;
    fp.color_hex = 0x4d5c32u;
    fp.kind = 2;
    fp.active = true;
    debris_.push_back(fp);
  }
  spawnFrontEjecta(ex, ey, -0.02, 1350.0, 22, 5, 2000.0);
  spawnSparks(ex, ey, -0.02, -cos_ob_, sin_ob_, 1800.0, 48, 2300.0);
}

void DeepArmorPenetration3DSolver::shearNearbyRivets(double impulse_gpa) {
  if (rivets_.empty()) return;
  int sheared_now = 0;
  for (auto& rv : rivets_) {
    if (rv.sheared) {
      ++sheared_now;
      continue;
    }
    const double dist = std::hypot(rv.v_local_m, rv.w_local_m);
    const double thresh = (impulse_gpa > 5.0) ? 0.34 : 0.24;
    if (dist <= thresh) {
      rv.sheared = true;
      const double spd = (420.0 + 480.0 * (1.0 - dist / (thresh + 0.05))) * (0.78 + 0.44 * nextRand());
      rv.vx = cos_ob_ * spd;
      rv.vy = -sin_ob_ * spd + (rv.v_local_m * 420.0) + (nextRand() - 0.5) * 90.0;
      rv.vz = (rv.w_local_m * 300.0) + (nextRand() - 0.5) * 70.0;
      rv.wx = (nextRand() - 0.5) * 420.0;
      rv.wy = (nextRand() - 0.5) * 420.0;
      rv.wz = (nextRand() - 0.5) * 420.0;
      ++sheared_now;
    }
  }
  summary_.sheared_rivets = sheared_now;
}

void DeepArmorPenetration3DSolver::triggerHeshHopkinsonSpall() {
  if (summary_.hesh_spall_triggered) return;
  summary_.hesh_spall_triggered = true;

  // Composite air gap or Kevlar spall liner strongly attenuates Hopkinson tensile wave scabbing!
  bool has_air_or_liner = false;
  for (const auto& ly : layers_) {
    if (ly.material == DeepArmorLayerMat::AirGap || ly.material == DeepArmorLayerMat::KevlarSpallLiner ||
        ly.material == DeepArmorLayerMat::UhmwpeDyneema) {
      has_air_or_liner = true;
    }
  }

  double bx = 0.0, by = 0.0, bz = 0.0;
  plateLocalToWorld(stack_end_u_m_ + 0.010, 0.0, 0.0, bx, by, bz);

  // Carve rear-face scab delamination pocket on last steel layer!
  auto& back_ly = layers_.back();
  back_ly.exit_bulge_m = std::max(back_ly.exit_bulge_m, has_air_or_liner ? 0.014 : 0.036);
  if (!back_ly.slices.empty()) {
    auto& back_sl = back_ly.slices.back();
    back_sl.radius_m = std::max(back_sl.radius_m, has_air_or_liner ? 0.025 : 0.068);
    back_sl.wall_temp_k = std::max(back_sl.wall_temp_k, 1180.0);
    back_sl.damage_01 = 1.0;
  }

  // Launch thick steel Hopkinson scab disc + high-velocity spall shower from back face!
  const int n_spall = has_air_or_liner ? 16 : 74;
  if (!has_air_or_liner) {
    DeepPenetrationDebris3D scab{};
    scab.x = bx;
    scab.y = by;
    scab.z = cfg_.cutaway_mode ? -0.025 : 0.0;
    scab.vx = cos_ob_ * 480.0;
    scab.vy = -sin_ob_ * 480.0;
    scab.vz = -12.0;
    scab.wx = 45.0;
    scab.wy = -55.0;
    scab.wz = 35.0;
    scab.sx = 0.018;
    scab.sy = 0.095;
    scab.sz = 0.095;
    scab.mass_kg = 1.25;
    scab.temp_k = 1150.0;
    scab.color_hex = 0x94a3b8u;
    scab.kind = 3;
    scab.active = true;
    debris_.push_back(scab);
  }
  spawnSpallCone(bx, by, 0.0, has_air_or_liner ? 340.0 : 880.0, n_spall, 0, 1480.0, 0.56);
  spawnSparks(bx, by, 0.0, cos_ob_, -sin_ob_, 1050.0, has_air_or_liner ? 22 : 68, 1850.0);
  shearNearbyRivets(9.5);
  summary_.outcome = has_air_or_liner ? "HESH ATTENUATED BY LINER" : "HESH HOPKINSON SCABBING";
}

void DeepArmorPenetration3DSolver::triggerApheInternalBurst() {
  if (summary_.aphe_detonated) return;
  summary_.aphe_detonated = true;
  summary_.aphe_flash_01 = 1.0;
  summary_.aphe_burst_x_m = proj_x_m_;
  summary_.aphe_burst_y_m = proj_y_m_;
  summary_.outcome = "PERFORATED + APHE BURST";
  // Spherical 3D explosive fragmentation of 37 mm Pak 36 shell body inside crew compartment!
  spawnSpallCone(proj_x_m_, proj_y_m_, -0.015, 920.0, 64, 4, 2100.0, 1.45);
  spawnSparks(proj_x_m_, proj_y_m_, -0.015, proj_dir_x_, proj_dir_y_, 1450.0, 64, 2450.0);
  proj_v_m_s_ = 0.0;
  proj_len_m_ = 0.0;
}

void DeepArmorPenetration3DSolver::recordWitnessMark(double y, double z, double radius_m, int kind) {
  if (std::abs(y) > 0.44 || std::abs(z) > 0.42) return;
  if (witness_marks_.size() < 96u) {
    WitnessImpactMark3D m{};
    m.y = y;
    m.z = z;
    m.radius_m = std::clamp(radius_m, 0.005, 0.036);
    m.heat_01 = 1.0;
    m.kind = kind;
    witness_marks_.push_back(m);
  }
  summary_.witness_hits += 1;
}

void DeepArmorPenetration3DSolver::updateShockWaves(double dt_us) {
  if (!summary_.impacted) return;
  const double dt_s = dt_us * 1e-6;
  const double since_imp = std::max(0.0, time_us_ - impact_time_us_);
  // Representative longitudinal wave speed across stack (~6400 m/s)
  const double c_eff = (cfg_.armor == DeepArmorPreset::BodyArmorNij4Ceramic) ? 7200.0 : 6100.0;
  const double travel_m = c_eff * (since_imp * 1e-6);

  summary_.shock_front_u_m = std::min(stack_end_u_m_, travel_m);
  if (travel_m > stack_end_u_m_) {
    summary_.release_wave_u_m = std::max(0.0, stack_end_u_m_ - (travel_m - stack_end_u_m_));
    // Trigger HESH / HE Hopkinson tensile scabbing right when the reflected release wave meets the rear steel!
    if (is_he_hesh_ && !summary_.hesh_spall_triggered &&
        (travel_m - stack_end_u_m_) >= 0.014) {
      triggerHeshHopkinsonSpall();
    }
  } else {
    summary_.release_wave_u_m = stack_end_u_m_;
  }

  // Paint live propagating shock & release stress pulse onto cutaway slices + radiative cooling
  const double pulse_decay = std::exp(-since_imp / 180.0);
  for (auto& ly : layers_) {
    if (ly.material == DeepArmorLayerMat::AirGap) continue;
    for (auto& sl : ly.slices) {
      const double u_abs = ly.u0_m + sl.u_local_m;
      const double d_fwd = std::abs(u_abs - summary_.shock_front_u_m);
      const double d_rev = (travel_m > stack_end_u_m_) ? std::abs(u_abs - summary_.release_wave_u_m) : 10.0;
      const double s_fwd = std::exp(-(d_fwd * d_fwd) / (0.022 * 0.022)) * pulse_decay;
      const double s_rev = 0.72 * std::exp(-(d_rev * d_rev) / (0.026 * 0.026)) * pulse_decay;
      sl.stress_01 = std::clamp(std::max(sl.stress_01 * std::exp(-dt_us / 48.0), std::max(s_fwd, s_rev)), 0.0, 1.0);
      // Gentle conductive/radiative cooling of the molten sheared tunnel wall
      if (sl.wall_temp_k > 310.0) {
        sl.wall_temp_k = 293.0 + (sl.wall_temp_k - 293.0) * std::exp(-dt_s * 1400.0);
      }
    }
  }
}

void DeepArmorPenetration3DSolver::updateDebrisAndSparks(double dt_us) {
  const double dt_s = dt_us * 1e-6;
  const double floor_y = -0.44;

  // Update sheared Renault FT-17 flying steel rivets (Newtonian SI drag + witness impact!)
  for (auto& rv : rivets_) {
    if (!rv.sheared || rv.hit_witness) continue;
    const double spd = std::hypot(rv.vx, std::hypot(rv.vy, rv.vz));
    const double inv_damp = 1.0 / (1.0 + 0.08 * spd * dt_s);
    rv.vx *= inv_damp;
    rv.vy = rv.vy * inv_damp - kGravity * dt_s;
    rv.vz *= inv_damp;
    rv.x += rv.vx * dt_s;
    rv.y += rv.vy * dt_s;
    rv.z += rv.vz * dt_s;
    rv.rx += rv.wx * dt_s;
    rv.ry += rv.wy * dt_s;
    rv.rz += rv.wz * dt_s;
    if (rv.x >= summary_.witness_x_m - 0.012 && rv.vx > 0.0) {
      rv.x = summary_.witness_x_m - 0.012;
      rv.vx = -rv.vx * 0.12;
      rv.vy *= 0.25;
      rv.vz *= 0.25;
      rv.hit_witness = true;
      recordWitnessMark(rv.y, rv.z, 0.011, 1);
      spawnSparks(rv.x, rv.y, rv.z, -1.0, 0.0, 260.0, 4, 1500.0);
    }
  }

  // Update 3D rigid tumbling debris (spall splinters, shear plug, ceramic shards, ERA flyer plates, APHE frags)
  for (auto& d : debris_) {
    if (!d.active) continue;
    const double area = std::max(1e-5, d.sy * d.sz);
    const double c_drag = (0.5 * kAirRho * 1.15 * area) / std::max(1e-4, d.mass_kg);
    const double spd = std::hypot(d.vx, std::hypot(d.vy, d.vz));
    const double inv_damp = 1.0 / (1.0 + c_drag * spd * dt_s);
    d.vx *= inv_damp;
    d.vy = d.vy * inv_damp - kGravity * dt_s;
    d.vz *= inv_damp;
    d.x += d.vx * dt_s;
    d.y += d.vy * dt_s;
    d.z += d.vz * dt_s;
    d.rx += d.wx * dt_s;
    d.ry += d.wy * dt_s;
    d.rz += d.wz * dt_s;
    d.temp_k = 293.0 + (d.temp_k - 293.0) * std::exp(-dt_s * 1800.0);

    // Witness plate impact capture!
    if (!d.hit_witness && d.vx > 0.0 && d.x >= summary_.witness_x_m - 0.015) {
      d.x = summary_.witness_x_m - 0.015;
      d.hit_witness = true;
      const double mark_r = (d.kind == 3) ? 0.028 : std::clamp(d.sy * 1.15, 0.006, 0.018);
      recordWitnessMark(d.y, d.z, mark_r, (d.kind == 3) ? 2 : (d.kind == 4 ? 3 : 0));
      if (spd > 120.0) {
        spawnSparks(d.x, d.y, d.z, -1.0, 0.0, spd * 0.45, 2, 1650.0);
      }
      d.vx = -d.vx * 0.14;
      d.vy *= 0.25;
      d.vz *= 0.25;
      d.wx *= 0.2;
      d.wy *= 0.2;
      d.wz *= 0.2;
    }
    // Proving-ground floor bounce
    if (d.y < floor_y) {
      d.y = floor_y;
      d.vy = std::abs(d.vy) * 0.22;
      d.vx *= 0.55;
      d.vz *= 0.55;
    }
  }

  // Update incandescent sparks
  for (auto& sp : sparks_) {
    if (!sp.active) continue;
    sp.age_us += dt_us;
    if (sp.age_us >= sp.life_us) {
      sp.active = false;
      continue;
    }
    const double spd = std::hypot(sp.vx, std::hypot(sp.vy, sp.vz));
    const double inv_damp = 1.0 / (1.0 + 1.8 * spd * dt_s);
    sp.vx *= inv_damp;
    sp.vy = sp.vy * inv_damp - kGravity * dt_s;
    sp.vz *= inv_damp;
    sp.x += sp.vx * dt_s;
    sp.y += sp.vy * dt_s;
    sp.z += sp.vz * dt_s;
    sp.temp_k = 300.0 + (sp.temp_k - 300.0) * std::exp(-dt_us / 110.0);
  }

  for (auto& m : witness_marks_) {
    m.heat_01 = std::max(0.22, m.heat_01 * std::exp(-dt_us / 420.0));
  }
}

void DeepArmorPenetration3DSolver::substepMicro(double dt_us) {
  const double dt_s = dt_us * 1e-6;
  time_us_ += dt_us;

  summary_.flash_intensity_01 *= std::exp(-dt_us / 38.0);
  summary_.aphe_flash_01 *= std::exp(-dt_us / 30.0);

  if (!summary_.fired) return;

  // Determine current plate-local coordinate of projectile nose
  double u = 0.0, v = 0.0, w = 0.0;
  worldToPlateLocal(proj_x_m_, proj_y_m_, 0.0, u, v, w);

  // Phase 1: Free flight before striking armor front face (u < 0)
  if (!summary_.impacted && u < 0.0) {
    const double ds = proj_v_m_s_ * dt_s;
    proj_x_m_ += proj_dir_x_ * ds;
    proj_y_m_ += proj_dir_y_ * ds;
    worldToPlateLocal(proj_x_m_, proj_y_m_, 0.0, u, v, w);
    if (u >= 0.0) {
      summary_.impacted = true;
      impact_time_us_ = time_us_;
      summary_.flash_intensity_01 = 1.0;

      // Critical ricochet check for KE projectiles on steeply sloped metallic armor!
      const double first_th_mm = layers_.empty() ? 50.0 : layers_[0].thickness_m * 1e3;
      const double overmatch = std::clamp((proj_diam_m_ * 1e3) / std::max(6.0, first_th_mm), 0.25, 3.0);
      const double crit_ric_deg =
          std::clamp(58.0 + 5.5 * std::log(overmatch + 0.75) + 0.0025 * std::max(0.0, proj_v0_m_s_ - 650.0), 56.0, 74.0);
      const bool can_ricochet = !is_shaped_charge_ && !is_he_hesh_ && (cfg_.obliquity_deg >= crit_ric_deg) &&
                                (cfg_.armor != DeepArmorPreset::BodyArmorNij4Ceramic);

      if (can_ricochet) {
        summary_.ricocheted = true;
        summary_.outcome = "RICOCHET DEFLECTED";
        // Gouge a visible melted trench along the entry face before skidding upward!
        carveBoreAt(0.006, v, proj_diam_m_ * 0.65, 1680.0, 0.65);
        carveBoreAt(0.012, v + 0.022, proj_diam_m_ * 0.55, 1520.0, 0.55);
        // Specularly deflect projectile upward along sloped plate face!
        const double nx = -cos_ob_, ny = sin_ob_;
        const double dn = proj_dir_x_ * nx + proj_dir_y_ * ny;
        proj_dir_x_ -= 1.88 * dn * nx;
        proj_dir_y_ -= 1.88 * dn * ny;
        const double dl = std::max(1e-6, std::hypot(proj_dir_x_, proj_dir_y_));
        proj_dir_x_ /= dl;
        proj_dir_y_ /= dl;
        proj_v_m_s_ *= 0.68;
        proj_len_m_ *= 0.85;
        summary_.residual_vel_m_s = proj_v_m_s_;
        summary_.peak_pressure_gpa = std::max(summary_.peak_pressure_gpa, 4.8);
        summary_.peak_temp_k = std::max(summary_.peak_temp_k, 1680.0);
        spawnFrontEjecta(proj_x_m_, proj_y_m_, 0.0, proj_v_m_s_ * 0.75, 24, 5, 1800.0);
        spawnSparks(proj_x_m_, proj_y_m_, 0.0, proj_dir_x_, proj_dir_y_, proj_v_m_s_ * 1.15, 46, 2200.0);
      } else if (is_he_hesh_) {
        // 125 mm HE-FRAG / HESH outer C-J explosive impact (~24 GPa): crater front + send Hopkinson wave!
        summary_.peak_pressure_gpa = 24.0;
        summary_.peak_temp_k = 2450.0;
        summary_.outcome = "HE BLAST -> SHOCK TRANSIT";
        carveBoreAt(0.014, v, 0.056, 2250.0, 0.95);
        max_u_reached_m_ = std::min(stack_end_u_m_, 0.032);
        // Trigger ERA if present on front face!
        if (!layers_.empty() && layers_[0].material == DeepArmorLayerMat::EraExplosive) {
          triggerEraDetonation(layers_[0]);
        }
        spawnFrontEjecta(proj_x_m_, proj_y_m_, 0.0, 1550.0, 36, 5, 2250.0);
        spawnSparks(proj_x_m_, proj_y_m_, 0.0, -cos_ob_, sin_ob_, 2100.0, 64, 2450.0);
        proj_v_m_s_ = 0.0;
        proj_len_m_ = 0.0;
        summary_.stopped = true;
      } else {
        // Initial ballistic contact shock & spark burst!
        summary_.outcome = "PENETRATING";
        spawnFrontEjecta(proj_x_m_, proj_y_m_, 0.0, std::min(1600.0, proj_v_m_s_ * 0.55), 14, 5, 1950.0);
        spawnSparks(proj_x_m_, proj_y_m_, 0.0, -cos_ob_, sin_ob_, std::min(2200.0, proj_v_m_s_ * 0.9), 36, 2200.0);
        // Subtle oblique plate normalization (ballistic cap / nose turns slightly toward plate normal)
        const double norm_turn = (cfg_.projectile == DeepProjectileKind::Apcbc75Kwk40 ? 0.14 : 0.07) * (cfg_.obliquity_deg * kPiD / 180.0);
        proj_dir_x_ = std::cos(-norm_turn);
        proj_dir_y_ = std::sin(-norm_turn);
      }
    }
    updateShockWaves(dt_us);
    updateDebrisAndSparks(dt_us);
    return;
  }

  // Phase 2: Post-ricochet outward flight
  if (summary_.ricocheted) {
    if (proj_x_m_ < 1.2 && proj_y_m_ < 0.85) {
      proj_x_m_ += proj_dir_x_ * proj_v_m_s_ * dt_s;
      proj_y_m_ += proj_dir_y_ * proj_v_m_s_ * dt_s;
    }
    updateShockWaves(dt_us);
    updateDebrisAndSparks(dt_us);
    return;
  }

  // Phase 3: Active Penetration inside Armor Stack (0 <= u < stack_end_u_m_)
  if (!summary_.stopped && !summary_.perforated && u >= 0.0 && u < stack_end_u_m_) {
    // Identify active layer
    DeepArmorLayerState* cur_ly = nullptr;
    for (auto& ly : layers_) {
      if (u >= ly.u0_m && u <= ly.u0_m + ly.thickness_m + 1e-9) {
        cur_ly = &ly;
        break;
      }
    }
    if (!cur_ly && !layers_.empty()) cur_ly = &layers_.back();

    if (cur_ly && cur_ly->material == DeepArmorLayerMat::AirGap) {
      // Free transit across internal air gap (riveted frame or ERA standoff)
      const double ds = proj_v_m_s_ * dt_s;
      proj_x_m_ += proj_dir_x_ * ds;
      proj_y_m_ += proj_dir_y_ * ds;
      summary_.penetration_vel_u_m_s = proj_v_m_s_;
      if (cfg_.armor == DeepArmorPreset::RenaultFt17Riveted) {
        shearNearbyRivets(6.2);
      }
    } else if (cur_ly) {
      // Trigger Kontakt-5 ERA detonation upon high-velocity entry!
      if (cur_ly->material == DeepArmorLayerMat::EraExplosive && !cur_ly->era_detonated && proj_v_m_s_ > 350.0) {
        triggerEraDetonation(*cur_ly);
      }

      // Trigger Lundberg ceramic interface dwell when hitting intact SiC / B4C ceramic!
      const bool is_ceramic =
          (cur_ly->material == DeepArmorLayerMat::SicCeramic || cur_ly->material == DeepArmorLayerMat::B4cCeramic);
      if (is_ceramic && cur_ly->max_damage_01 < 0.08 && dwell_rem_us_ <= 0.0) {
        const double t_wave_us = (2.0 * cur_ly->thickness_m / cur_ly->c_sound_m_s) * 1e6;
        const double factor = std::clamp(1.65 * std::exp(-std::max(0.0, proj_v_m_s_ - 880.0) / 1500.0), 0.45, 2.8);
        dwell_rem_us_ = t_wave_us * factor;
        // Spawn initial shattered Voronoi ceramic front burst
        spawnFrontEjecta(proj_x_m_, proj_y_m_, 0.0, std::min(950.0, proj_v_m_s_ * 0.42), 20, 1, 950.0);
      }

      // Compute effective dynamic cavity resistance R_t (enhanced by ceramic dwell, NERA bulging & ERA disruption)
      double rt_pa = cur_ly->r_t_gpa * 1e9;
      double rho_t = cur_ly->rho_kg_m3;
      if (dwell_rem_us_ > 0.0 && is_ceramic) {
        dwell_rem_us_ = std::max(0.0, dwell_rem_us_ - dt_us);
        rt_pa *= 3.4;  // Interface defeat dwells nose on ultra-hard ceramic face!
        summary_.outcome = "CERAMIC DWELL";
      } else {
        summary_.outcome = "PENETRATING";
      }
      if (cur_ly->material == DeepArmorLayerMat::NeraSandwich) {
        // Bulging steel-elastomer-steel plates feed oblique material laterally into HEAT jet & KE rod!
        const double nera_mult = is_shaped_charge_ ? 2.65 : 1.38;
        rt_pa *= nera_mult;
        if (is_shaped_charge_) jet_coherence_ = std::max(0.15, jet_coherence_ * std::exp(-dt_us / 35.0));
      }

      // Effective impact speed accounting for jet coherence degradation from ERA/NERA
      const double v_eff = proj_v_m_s_ * (is_shaped_charge_ ? (0.35 + 0.65 * jet_coherence_) : 1.0);
      const double p_stag_gpa = 0.5 * proj_rho_ * v_eff * v_eff * 1e-9;
      summary_.peak_pressure_gpa = std::max(summary_.peak_pressure_gpa, p_stag_gpa);

      double u_pen = 0.0;
      if (is_eroding_rod_) {
        // Exact Alekseevskii-Tate eroding long-rod / shaped-charge jet ODE!
        const double rt_scaled = rt_pa * (is_shaped_charge_ ? (1.0 / std::max(0.22, jet_coherence_)) : 1.0);
        u_pen = analyticalTateHydrodynamicVelocity(v_eff, proj_rho_, rho_t, proj_yp_pa_, rt_scaled);
        const double v_erode = std::max(0.0, proj_v_m_s_ - u_pen);
        proj_len_m_ = std::max(0.0, proj_len_m_ - v_erode * dt_s);
        // Rear rod deceleration: dv/dt = -Y_p / (rho_p * L)
        if (proj_len_m_ > 0.008) {
          const double dv_dt = -proj_yp_pa_ / (proj_rho_ * std::max(0.025, proj_len_m_));
          proj_v_m_s_ = std::max(0.0, proj_v_m_s_ + dv_dt * dt_s);
        } else {
          proj_v_m_s_ = 0.0;
        }
        // Ceramic dwell erodes nose violently even while u_pen ~ 0
        if (dwell_rem_us_ > 0.0 && is_ceramic) {
          cur_ly->ceramic_cone_r_m = std::max(cur_ly->ceramic_cone_r_m, proj_diam_m_ * 1.45);
          cur_ly->max_damage_01 = std::min(1.0, cur_ly->max_damage_01 + 0.14 * (dt_us / 5.0));
        }
      } else {
        // Rigid/semi-deforming AP / APHE / APCBC / 7.62 M993 cavity expansion deceleration!
        const double r_p = 0.5 * proj_diam_m_;
        const double area = kPiD * r_p * r_p;
        // Dynamic cavity resistance force F = A * (R_t + 0.5 * rho_t * v^2) scaled to match authentic De Marre RHA limits!
        const double rha_factor = cur_ly->rha_eff_ke;
        const double drag_force = area * (rt_pa * 0.52 * rha_factor + 0.42 * rho_t * proj_v_m_s_ * proj_v_m_s_);
        const double decel = drag_force / std::max(1e-4, proj_mass_kg_);
        proj_v_m_s_ = std::max(0.0, proj_v_m_s_ - decel * dt_s);
        u_pen = (dwell_rem_us_ > 0.0 && is_ceramic) ? (proj_v_m_s_ * 0.12) : proj_v_m_s_;
        // Slight nose mushrooming/blunting on high-hardness/ceramic steel
        if (cur_ly->yield_gpa > 1.3 && proj_len_m_ > proj_len_0_m_ * 0.58) {
          proj_len_m_ -= 0.14 * u_pen * dt_s;
        }
      }

      summary_.penetration_vel_u_m_s = u_pen;
      const double ds = u_pen * dt_s;
      proj_x_m_ += proj_dir_x_ * ds;
      proj_y_m_ += proj_dir_y_ * ds;
      worldToPlateLocal(proj_x_m_, proj_y_m_, 0.0, u, v, w);
      max_u_reached_m_ = std::max(max_u_reached_m_, u);

      // Hydrodynamic crater radius expansion: r_cav = r_p * sqrt(1 + rho_p*(v-u)^2 / (2*R_t))
      const double r_p = 0.5 * proj_diam_m_;
      const double v_rel = is_eroding_rod_ ? std::max(0.0, proj_v_m_s_ - u_pen) : proj_v_m_s_ * 0.5;
      const double exp_ratio = std::sqrt(1.0 + std::clamp((proj_rho_ * v_rel * v_rel) / std::max(2e8, 2.0 * rt_pa), 0.15, 5.2));
      double r_cav = std::clamp(r_p * exp_ratio, r_p * 1.08, r_p * (is_shaped_charge_ ? 2.45 : 1.95));
      if (cur_ly->material == DeepArmorLayerMat::BallisticClay) {
        // Temporary gelatin/clay cavitation bulge proportional to kinetic energy!
        r_cav = std::clamp(r_p * 2.8, 0.012, 0.055);
      }

      // Adiabatic shear heating temperature of cavity wall [K]
      const double shear_temp = std::clamp(
          420.0 + (is_shaped_charge_ ? 1950.0 : 1480.0) * std::min(1.25, p_stag_gpa / 8.0), 420.0, 2450.0);
      summary_.peak_temp_k = std::max(summary_.peak_temp_k, shear_temp);
      carveBoreAt(u, v, r_cav, shear_temp, 0.25);

      // Update Back-Face Signature (BFS) for NIJ IV body armor or ductile backplate bulge!
      if (cfg_.armor == DeepArmorPreset::BodyArmorNij4Ceramic) {
        const double uhmwpe_u = layers_[0].thickness_m + layers_[1].thickness_m;
        const double bfs_m = (u > layers_[0].thickness_m)
                                 ? std::max(0.0, (u - uhmwpe_u) + layers_[1].exit_bulge_m)
                                 : (layers_[1].exit_bulge_m * 0.65 + 0.008 * cur_ly->max_damage_01);
        summary_.backface_bfs_mm = std::max(summary_.backface_bfs_mm, bfs_m * 1e3);
      } else if (!layers_.empty()) {
        summary_.backface_bfs_mm = std::max(summary_.backface_bfs_mm, layers_.back().exit_bulge_m * 1e3);
      }

      // Continuous molten backward sparks during active burrowing!
      if (time_us_ - last_spark_us_ >= 4.0 && u_pen > 60.0) {
        last_spark_us_ = time_us_;
        spawnSparks(proj_x_m_, proj_y_m_, -0.008, -proj_dir_x_, -proj_dir_y_,
                    std::min(1900.0, proj_v_m_s_ * 0.72), 6, shear_temp);
      }

      // Check Renault FT-17 rivet shearing once shock hits the 16 mm plate!
      if (cfg_.armor == DeepArmorPreset::RenaultFt17Riveted && u > 0.005) {
        shearNearbyRivets(p_stag_gpa);
      }

      // Check arrest (rod completely eroded OR rigid shell velocity dropped below arrest threshold!)
      const bool arrested = (is_eroding_rod_ && (proj_len_m_ <= 0.012 || u_pen <= 5.0) && dwell_rem_us_ <= 0.0) ||
                            (!is_eroding_rod_ && proj_v_m_s_ <= 22.0);
      if (arrested) {
        summary_.stopped = true;
        proj_v_m_s_ = 0.0;
        summary_.residual_vel_m_s = 0.0;
        if (cfg_.armor == DeepArmorPreset::BodyArmorNij4Ceramic && u <= layers_[0].thickness_m + layers_[1].thickness_m + 0.012) {
          summary_.backface_bfs_mm = std::max(summary_.backface_bfs_mm, 19.5 + 8.0 * std::min(1.0, p_stag_gpa / 6.0));
          layers_[1].exit_bulge_m = std::max(layers_[1].exit_bulge_m, summary_.backface_bfs_mm * 1e-3);
          summary_.outcome = (summary_.backface_bfs_mm <= 44.0) ? "STOPPED (NIJ IV PASS)" : "STOPPED (BFS > 44 mm)";
        } else if (summary_.era_detonated && is_shaped_charge_) {
          summary_.outcome = "STOPPED BY ERA + NERA";
        } else {
          summary_.outcome = std::string("STOPPED IN ") + deepArmorLayerMatName(cur_ly->material);
        }
      }
    }

    // Check full back-face breakout / perforation!
    worldToPlateLocal(proj_x_m_, proj_y_m_, 0.0, u, v, w);
    if (!summary_.stopped && u >= stack_end_u_m_) {
      summary_.perforated = true;
      exit_time_us_ = time_us_;
      summary_.residual_vel_m_s = proj_v_m_s_;
      summary_.outcome = "PERFORATED";

      // Check if backed by Kevlar spall liner or UHMWPE (suppresses ~65% of fine spall!)
      const bool has_liner = !layers_.empty() &&
                             (layers_.back().material == DeepArmorLayerMat::KevlarSpallLiner ||
                              layers_.back().material == DeepArmorLayerMat::UhmwpeDyneema);

      // Eject heavy circular cylindrical steel Shear Plug ahead of emerging penetrator!
      if (!shear_plug_ejected_ && cfg_.armor != DeepArmorPreset::BodyArmorNij4Ceramic) {
        shear_plug_ejected_ = true;
        DeepPenetrationDebris3D plug{};
        plug.x = proj_x_m_ + proj_dir_x_ * 0.022;
        plug.y = proj_y_m_ + proj_dir_y_ * 0.022;
        plug.z = cfg_.cutaway_mode ? -0.012 : 0.0;
        const double plug_v = std::clamp(proj_v_m_s_ * 0.88, 220.0, 1450.0);
        plug.vx = proj_dir_x_ * plug_v;
        plug.vy = proj_dir_y_ * plug_v + 28.0;
        plug.vz = -18.0;
        plug.wx = 85.0;
        plug.wy = -110.0;
        plug.wz = 60.0;
        const double pd = std::clamp(proj_diam_m_ * 1.45, 0.022, 0.078);
        plug.sx = std::clamp(layers_.back().thickness_m * 0.35, 0.014, 0.042);
        plug.sy = pd;
        plug.sz = pd;
        plug.mass_kg = 7850.0 * plug.sx * plug.sy * plug.sz;
        plug.temp_k = 1480.0;
        plug.color_hex = 0xfb923cu;
        plug.kind = 3;
        plug.active = true;
        debris_.push_back(plug);
      }

      // Eject dramatic conical behind-armor incandescent Spall Cone!
      if (!back_spall_emitted_) {
        back_spall_emitted_ = true;
        const int n_spall = has_liner ? 28 : 88;
        const double cone_ang = is_shaped_charge_ ? 0.34 : 0.52;
        const double spall_v = std::clamp(proj_v_m_s_ * 0.82, 320.0, 1850.0);
        spawnSpallCone(proj_x_m_, proj_y_m_, 0.0, spall_v, n_spall, 0, is_shaped_charge_ ? 2150.0 : 1650.0, cone_ang);
        spawnSparks(proj_x_m_, proj_y_m_, 0.0, proj_dir_x_, proj_dir_y_, spall_v * 1.25, has_liner ? 30 : 72, 2250.0);
      }
      if (cfg_.armor == DeepArmorPreset::RenaultFt17Riveted) {
        shearNearbyRivets(8.5);
      }
    }
  } else if (summary_.perforated && !summary_.aphe_detonated && proj_v_m_s_ > 1.0) {
    // Phase 4: Residual penetrator exits into interior compartment & strikes rear Witness Bulkhead!
    const double ds = proj_v_m_s_ * dt_s;
    proj_x_m_ += proj_dir_x_ * ds;
    proj_y_m_ += proj_dir_y_ * ds;

    // 37 mm Pak 36 APHE base fuze bursts inside the crew compartment (~0.14 m behind armor!)
    if (has_aphe_fuze_ && proj_x_m_ >= stack_end_u_m_ * cos_ob_ + 0.14) {
      triggerApheInternalBurst();
    } else if (proj_x_m_ >= summary_.witness_x_m - 0.015) {
      proj_x_m_ = summary_.witness_x_m - 0.015;
      recordWitnessMark(proj_y_m_, cfg_.cutaway_mode ? -0.01 : 0.0, std::max(0.016, proj_diam_m_ * 0.85), 2);
      spawnSparks(proj_x_m_, proj_y_m_, 0.0, -1.0, 0.0, std::min(1600.0, proj_v_m_s_ * 0.65), 34, 2100.0);
      proj_v_m_s_ = 0.0;
    }
  }

  updateShockWaves(dt_us);
  updateDebrisAndSparks(dt_us);
}

DeepArmorPenetrationSummary DeepArmorPenetration3DSolver::step(double dt_us) {
  const double clamped_dt = std::clamp(dt_us, 0.0, 80.0);
  if (clamped_dt > 0.0) {
    // Substep at <= 1.0 us for ultra-accurate Tate ODE & thin ceramic dwell integration!
    const int n_sub = std::max(1, static_cast<int>(std::ceil(clamped_dt / 1.0)));
    const double sub_dt = clamped_dt / static_cast<double>(n_sub);
    for (int i = 0; i < n_sub; ++i) {
      substepMicro(sub_dt);
    }
  }

  summary_.sim_time_us = time_us_;
  summary_.current_vel_m_s = proj_v_m_s_;
  summary_.proj_len_current_mm = proj_len_m_ * 1e3;
  summary_.proj_tip_x_m = proj_x_m_;
  summary_.proj_tip_y_m = proj_y_m_;
  summary_.proj_dir_x = proj_dir_x_;
  summary_.proj_dir_y = proj_dir_y_;
  summary_.penetrated_depth_mm = max_u_reached_m_ * 1e3;
  return summary_;
}

std::string DeepArmorPenetration3DSolver::statusJson() const {
  std::ostringstream os;
  os << std::fixed << std::setprecision(2);
  os << "{"
     << "\"armor\":\"" << deepArmorPresetName(cfg_.armor) << "\","
     << "\"projectile\":\"" << deepProjectileName(cfg_.projectile) << "\","
     << "\"sim_time_us\":" << summary_.sim_time_us << ","
     << "\"impact_vel_m_s\":" << summary_.impact_vel_m_s << ","
     << "\"current_vel_m_s\":" << summary_.current_vel_m_s << ","
     << "\"residual_vel_m_s\":" << summary_.residual_vel_m_s << ","
     << "\"penetration_vel_u_m_s\":" << summary_.penetration_vel_u_m_s << ","
     << "\"proj_len_initial_mm\":" << summary_.proj_len_initial_mm << ","
     << "\"proj_len_current_mm\":" << summary_.proj_len_current_mm << ","
     << "\"proj_diam_mm\":" << summary_.proj_diam_mm << ","
     << "\"penetrated_depth_mm\":" << summary_.penetrated_depth_mm << ","
     << "\"total_stack_thickness_mm\":" << summary_.total_stack_thickness_mm << ","
     << "\"total_rha_equiv_mm\":" << summary_.total_rha_equiv_mm << ","
     << "\"predicted_rha_pen_mm\":" << summary_.predicted_rha_pen_mm << ","
     << "\"obliquity_deg\":" << cfg_.obliquity_deg << ","
     << "\"peak_pressure_gpa\":" << summary_.peak_pressure_gpa << ","
     << "\"peak_temp_k\":" << summary_.peak_temp_k << ","
     << "\"ceramic_dwell_us\":" << summary_.ceramic_dwell_us << ","
     << "\"backface_bfs_mm\":" << summary_.backface_bfs_mm << ","
     << "\"sheared_rivets\":" << summary_.sheared_rivets << ","
     << "\"spall_fragments\":" << summary_.spall_fragments << ","
     << "\"witness_hits\":" << summary_.witness_hits << ","
     << "\"fired\":" << (summary_.fired ? "true" : "false") << ","
     << "\"impacted\":" << (summary_.impacted ? "true" : "false") << ","
     << "\"perforated\":" << (summary_.perforated ? "true" : "false") << ","
     << "\"ricocheted\":" << (summary_.ricocheted ? "true" : "false") << ","
     << "\"stopped\":" << (summary_.stopped ? "true" : "false") << ","
     << "\"era_detonated\":" << (summary_.era_detonated ? "true" : "false") << ","
     << "\"aphe_detonated\":" << (summary_.aphe_detonated ? "true" : "false") << ","
     << "\"hesh_spall_triggered\":" << (summary_.hesh_spall_triggered ? "true" : "false") << ","
     << "\"cutaway_mode\":" << (cfg_.cutaway_mode ? "true" : "false") << ","
     << "\"outcome\":\"" << summary_.outcome << "\""
     << "}";
  return os.str();
}

}  // namespace ms
