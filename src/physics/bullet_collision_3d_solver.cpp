// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/bullet_collision_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ms {

namespace {
constexpr double kPiB = 3.14159265358979323846;
constexpr double kRadToDegB = 180.0 / kPiB;
}  // namespace

BulletColPresetKind parseBulletColPresetKind(std::string_view name) noexcept {
  if (name == "crimean_lead_fusion" || name == "lead" || name == "fusion") return BulletColPresetKind::CrimeanLeadFusion;
  if (name == "ap_tungsten_split" || name == "tungsten" || name == "ap") return BulletColPresetKind::ApTungstenSplit;
  if (name == "grazing_ricochet" || name == "grazing" || name == "offset") return BulletColPresetKind::GrazingRicochet;
  return BulletColPresetKind::FmjSupersonicSplash;
}

BulletCollision3DSolver::BulletCollision3DSolver(const BulletColConfig& cfg) {
  configure(cfg);
}

double BulletCollision3DSolver::nextRand() noexcept {
  rng_ = rng_ * 1664525u + 1013904223u;
  return static_cast<double>((rng_ >> 8) & 0xFFFFFFu) / 16777216.0;
}

BulletCollision3DSolver::BulletMat BulletCollision3DSolver::bulletMat(bool is_right) const noexcept {
  BulletMat m{};
  const double cal_scale = std::pow(cfg_.caliber_mm / 7.62, 3.0);
  if (cfg_.preset == BulletColPresetKind::CrimeanLeadFusion) {
    m.rho = 11340.0; m.yield_mpa = 48.0; m.melt_k = 600.0;
    m.mass_g = 14.5 * cal_scale; m.soft_lead = true; m.hard_tungsten = false;
  } else if (cfg_.preset == BulletColPresetKind::ApTungstenSplit && !is_right) {
    // Left bullet is a hard sintered tungsten-carbide AP core!
    m.rho = 15800.0; m.yield_mpa = 1850.0; m.melt_k = 3100.0;
    m.mass_g = 13.8 * cal_scale; m.soft_lead = false; m.hard_tungsten = true;
  } else {
    // Copper-jacketed FMJ lead-core rifle bullet
    m.rho = 10650.0; m.yield_mpa = 240.0; m.melt_k = 600.0;
    m.mass_g = 9.7 * cal_scale; m.soft_lead = false; m.hard_tungsten = false;
  }
  return m;
}

void BulletCollision3DSolver::configure(const BulletColConfig& cfg) {
  cfg_ = cfg;
  cfg_.left_speed_ms = std::clamp(cfg_.left_speed_ms, 250.0, 1250.0);
  cfg_.right_speed_ms = std::clamp(cfg_.right_speed_ms, 250.0, 1250.0);
  cfg_.caliber_mm = std::clamp(cfg_.caliber_mm, 5.56, 14.5);
  cfg_.offset_mm = std::clamp(cfg_.offset_mm, 0.0, 12.0);
  reset();
}

void BulletCollision3DSolver::reset() {
  launched_ = false;
  time_us_ = 0.0;
  impact_time_us_ = 0.0;
  l_crush_ = r_crush_ = 0.0;
  l_mush_ = r_mush_ = 1.0;
  corona_r_m_ = 0.0;
  shock_ring_r_ = 0.0;
  rng_ = 0xB011E755u;
  frags_.clear();

  const double off_vis = (cfg_.offset_mm * 1e-3) * kVisScale;
  const double half_len_vis = (cfg_.caliber_mm * 1.85e-3) * kVisScale;
  lx_ = -0.78 - half_len_vis;
  rx_ = +0.78 + half_len_vis;
  ly_ = kCenterY + 0.5 * off_vis;
  ry_ = kCenterY - 0.5 * off_vis;
  l_vx_ = (cfg_.left_speed_ms * 1e-6) * kVisScale;   // studio m / us
  r_vx_ = -(cfg_.right_speed_ms * 1e-6) * kVisScale;
  l_vy_ = r_vy_ = 0.0;
  l_pitch_ = r_pitch_ = 0.0;
  l_omega_ = r_omega_ = 0.0;

  const auto ml = bulletMat(false);
  const auto mr = bulletMat(true);
  const double v_rel = cfg_.left_speed_ms + cfg_.right_speed_ms;
  const double mu_kg = (ml.mass_g * mr.mass_g / (ml.mass_g + mr.mass_g)) * 1e-3;

  summary_ = BulletColSummary{};
  summary_.preset_name = (cfg_.preset == BulletColPresetKind::CrimeanLeadFusion) ? "Crimean Lead Minie Fusion Weld"
                       : (cfg_.preset == BulletColPresetKind::ApTungstenSplit)   ? "Tungsten AP Core vs FMJ Split"
                       : (cfg_.preset == BulletColPresetKind::GrazingRicochet)   ? "Off-Axis Grazing Shear & Spin"
                                                                                 : "7.62 mm FMJ Supersonic Splash";
  summary_.closing_speed_ms = v_rel;
  summary_.com_energy_j = 0.5 * mu_kg * v_rel * v_rel;
  summary_.hugoniot_pressure_gpa = 0.5 * (0.5 * (ml.rho + mr.rho)) * (0.5 * v_rel) * (0.5 * v_rel) * 1e-9;
  summary_.melt_temp_k = std::min(ml.melt_k, mr.melt_k);
  summary_.interface_temp_k = 300.0;
  summary_.outcome = "TWO SUPERSONIC BULLETS INBOUND -- ULTRA-SLOW-MOTION MACRO READY";
}

void BulletCollision3DSolver::fire() {
  reset();
  launched_ = true;
}

void BulletCollision3DSolver::triggerCollision() {
  summary_.collided = true;
  impact_time_us_ = time_us_;

  const auto ml = bulletMat(false);
  const auto mr = bulletMat(true);
  const double v_rel = cfg_.left_speed_ms + cfg_.right_speed_ms;
  const double norm_off = cfg_.offset_mm / std::max(1.0, cfg_.caliber_mm);  // b / D
  const double p_gpa = summary_.hugoniot_pressure_gpa;

  // Classify physical collision regime from impact parameter b/D, closing velocity & material hardness!
  const bool is_grazing = (norm_off >= 0.36);
  const bool is_ap_split = (ml.hard_tungsten && !mr.hard_tungsten && !is_grazing);
  const bool is_fusion = (!is_grazing && !is_ap_split && (ml.soft_lead || v_rel < 1050.0));

  summary_.grazing_deflected = is_grazing;
  summary_.core_split_target = is_ap_split;
  summary_.fused_weld = is_fusion;

  // Center-of-momentum residual longitudinal velocity (exact linear momentum conservation!)
  const double v_com_ms = (ml.mass_g * cfg_.left_speed_ms - mr.mass_g * cfg_.right_speed_ms) / (ml.mass_g + mr.mass_g);
  const double v_com_vis = (v_com_ms * 1e-6) * kVisScale;

  // Adiabatic plastic work heating at collision interface (Taylor-Quinney beta = 0.9)
  const double eps_p = is_grazing ? 0.85 : (is_fusion ? 1.85 : 2.65);
  const double flow_mpa = 0.5 * (ml.yield_mpa + mr.yield_mpa) * (1.0 + 0.35 * std::log(std::max(1.0, v_rel / 100.0)));
  const double dT_k = (0.90 * (flow_mpa * 1e6) * eps_p) / (10800.0 * 145.0) +
                      (is_grazing ? 0.14 : 0.36) * (0.25 * v_rel * v_rel) / 145.0 + p_gpa * 95.0;
  summary_.interface_temp_k = std::clamp(300.0 + dT_k, 380.0, 2950.0);

  int n_splash = 0;
  if (is_grazing) {
    summary_.regime_code = "GRAZING_SHEAR_RICOCHET";
    const double defl_rad = std::clamp(0.18 + 0.34 * (1.0 - std::min(1.0, norm_off / 1.35)), 0.14, 0.52);
    summary_.deflection_deg = defl_rad * kRadToDegB;
    summary_.spin_rate_krad_s = std::clamp((v_rel / std::max(4.0, cfg_.caliber_mm)) * 0.14, 4.0, 34.0);
    summary_.plastic_work_pct = 26.0;
    summary_.splash_ke_pct = 16.0;
    summary_.residual_ke_pct = 58.0;

    // Both bullets deflect off-axis with high opposing angular spin!
    const double spd_l = (cfg_.left_speed_ms * 0.74 * 1e-6) * kVisScale;
    const double spd_r = (cfg_.right_speed_ms * 0.74 * 1e-6) * kVisScale;
    l_vx_ = spd_l * std::cos(defl_rad);
    l_vy_ = +spd_l * std::sin(defl_rad);
    r_vx_ = -spd_r * std::cos(defl_rad);
    r_vy_ = -spd_r * std::sin(defl_rad);
    l_omega_ = +0.045;
    r_omega_ = +0.045;
    n_splash = 48;
    summary_.outcome = "GRAZING COLLISION! SHEAR GOUGE SPINS & DEFLECTS BOTH BULLETS OFF-AXIS";
  } else if (is_fusion) {
    summary_.regime_code = "PLASTIC_FUSION_WELD";
    summary_.deflection_deg = 0.0;
    summary_.spin_rate_krad_s = 0.0;
    summary_.plastic_work_pct = 86.0;
    summary_.splash_ke_pct = 9.0;
    summary_.residual_ke_pct = 5.0;
    l_vx_ = v_com_vis; r_vx_ = v_com_vis;
    l_vy_ = r_vy_ = 0.0;
    n_splash = 24;
    summary_.outcome = "FUSION WELDED! SOFT LEAD BULLETS PRESSURE-WELDED INTO ONE TWIN PANCAKE!";
  } else if (is_ap_split) {
    summary_.regime_code = "AP_CORE_SPLITTING";
    summary_.deflection_deg = 3.5;
    summary_.spin_rate_krad_s = 2.8;
    summary_.plastic_work_pct = 38.0;
    summary_.splash_ke_pct = 34.0;
    summary_.residual_ke_pct = 28.0;
    // Hard tungsten core punches straight through at reduced velocity while soft FMJ shatters violently!
    l_vx_ = (cfg_.left_speed_ms * 0.42 * 1e-6) * kVisScale;
    r_vx_ = l_vx_ * 0.65;
    r_vy_ = -0.004;
    r_omega_ = -0.025;
    n_splash = 88;
    summary_.outcome = "TUNGSTEN AP CORE SLICED RIGHT THROUGH SOFT FMJ & SHATTERED ITS JACKET!";
  } else {
    summary_.regime_code = "HYDRODYNAMIC_SPLASH";
    summary_.deflection_deg = 0.0;
    summary_.spin_rate_krad_s = 0.0;
    summary_.plastic_work_pct = 48.0;
    summary_.splash_ke_pct = 46.0;
    summary_.residual_ke_pct = 6.0;
    l_vx_ = v_com_vis; r_vx_ = v_com_vis;
    l_vy_ = r_vy_ = 0.0;
    n_splash = 96;
    summary_.outcome = "SUPERSONIC HYDRODYNAMIC SPLASH! 360 DEG MOLTEN LEAD & COPPER CORONA!";
  }

  // Spawn 3D radial splash corona droplets (molten lead core + peeled copper jacket strips!)
  frags_.clear();
  frags_.reserve(static_cast<std::size_t>(n_splash));
  const double cx = 0.5 * (lx_ + rx_);
  const double cy = 0.5 * (ly_ + ry_);
  for (int i = 0; i < n_splash; ++i) {
    BulletSplashFrag3D f{};
    const double az = (2.0 * kPiB * static_cast<double>(i)) / static_cast<double>(n_splash) + (nextRand() - 0.5) * 0.16;
    const bool is_copper = (i % 3 == 0) && !ml.soft_lead;
    f.is_copper_jacket = is_copper;
    f.is_molten_lead = !is_copper;
    f.x = cx + (nextRand() - 0.5) * 0.04;
    f.y = cy + 0.05 * std::sin(az);
    f.z = 0.05 * std::cos(az);

    const double rad_spd = (is_fusion ? 0.0045 : (is_grazing ? 0.011 : 0.0175)) * (0.55 + 0.85 * nextRand()) * (v_rel / 1500.0);
    const double ax_spread = is_ap_split ? (0.006 + 0.008 * nextRand()) : ((nextRand() - 0.5) * (is_grazing ? 0.012 : 0.0045));
    f.vx = v_com_vis + ax_spread;
    f.vy = rad_spd * std::sin(az);
    f.vz = rad_spd * std::cos(az);
    f.rx = nextRand() * 6.28; f.ry = nextRand() * 6.28; f.rz = nextRand() * 6.28;
    f.wx = (nextRand() - 0.5) * 0.14; f.wy = (nextRand() - 0.5) * 0.14; f.wz = (nextRand() - 0.5) * 0.14;
    f.radius_m = is_copper ? (0.018 + 0.016 * nextRand()) : (0.012 + 0.014 * nextRand());
    f.active = true;
    frags_.push_back(f);
  }
  summary_.splash_count = n_splash;
}

BulletColSummary BulletCollision3DSolver::step(double dt_s) {
  const double dt = std::clamp(dt_s, 0.0, 0.025);
  if (!launched_ || dt <= 0.0) return summary_;

  const double dt_us = dt * 52.0;  // Ultra-slow-motion 19,200x (~135 us in 2.6 s -> ~1M FPS macro feel!)
  time_us_ += dt_us;
  summary_.sim_time_us = time_us_;

  const double half_len_vis = (cfg_.caliber_mm * 1.85e-3) * kVisScale;
  if (!summary_.collided) {
    lx_ += l_vx_ * dt_us;
    rx_ += r_vx_ * dt_us;
    const double nose_l = lx_ + half_len_vis;
    const double nose_r = rx_ - half_len_vis;
    if (nose_l >= nose_r) {
      triggerCollision();
    }
  } else {
    const double t_after = std::max(0.0, time_us_ - impact_time_us_);
    const double crush_rate = 1.0 - std::exp(-t_after / 18.0);
    const auto ml = bulletMat(false);
    const auto mr = bulletMat(true);

    if (summary_.grazing_deflected) {
      l_crush_ = 0.28 * crush_rate;
      r_crush_ = 0.28 * crush_rate;
      l_mush_ = 1.0 + 0.32 * crush_rate;
      r_mush_ = 1.0 + 0.32 * crush_rate;
    } else if (summary_.core_split_target) {
      l_crush_ = 0.22 * crush_rate;   // Hard tungsten core stays mostly intact!
      r_crush_ = 0.88 * crush_rate;   // Soft FMJ completely mushrooms & splits!
      l_mush_ = 1.0 + 0.26 * crush_rate;
      r_mush_ = 1.0 + 1.48 * crush_rate;
    } else if (summary_.fused_weld) {
      l_crush_ = 0.68 * crush_rate;
      r_crush_ = 0.68 * crush_rate;
      l_mush_ = 1.0 + 1.28 * crush_rate;
      r_mush_ = 1.0 + 1.28 * crush_rate;
    } else {
      l_crush_ = 0.78 * crush_rate;
      r_crush_ = 0.78 * crush_rate;
      l_mush_ = 1.0 + 1.52 * crush_rate;
      r_mush_ = 1.0 + 1.52 * crush_rate;
    }
    summary_.left_mushroom_ratio = l_mush_;
    summary_.right_mushroom_ratio = r_mush_;

    // Advance COM / deflected bullet kinematics
    if (summary_.fused_weld || (!summary_.grazing_deflected && !summary_.core_split_target)) {
      const double com_x = 0.5 * (lx_ + rx_) + l_vx_ * dt_us;
      const double sep_l = half_len_vis * (1.0 - 0.72 * l_crush_);
      const double sep_r = half_len_vis * (1.0 - 0.72 * r_crush_);
      lx_ = com_x - sep_l;
      rx_ = com_x + sep_r;
    } else {
      lx_ += l_vx_ * dt_us; ly_ += l_vy_ * dt_us; l_pitch_ += l_omega_ * dt_us;
      rx_ += r_vx_ * dt_us; ry_ += r_vy_ * dt_us; r_pitch_ += r_omega_ * dt_us;
    }

    // Expanding radial splash corona disk & spherical acoustic collision shock wave!
    const double max_cor = summary_.fused_weld ? 0.34 : (summary_.grazing_deflected ? 0.42 : 0.78);
    corona_r_m_ = max_cor * (1.0 - std::exp(-t_after / 24.0));
    summary_.corona_radius_mm = (corona_r_m_ / kVisScale) * 1000.0;
    shock_ring_r_ = std::min(1.65, t_after * 0.022);

    for (auto& f : frags_) {
      if (!f.active) continue;
      f.x += f.vx * dt_us;
      f.y += f.vy * dt_us;
      f.z += f.vz * dt_us;
      f.rx += f.wx * dt_us; f.ry += f.wy * dt_us; f.rz += f.wz * dt_us;
    }
    (void)ml; (void)mr;
  }
  return summary_;
}

BulletColMeshData BulletCollision3DSolver::buildBulletMesh(bool is_right) const {
  // High-resolution 26x20 revolved 3D ogive-cylinder bullet mesh with live Taylor mushrooming,
  // scalloped rosette rim & adiabatic orange-white thermal glow at the crushed impact nose!
  BulletColMeshData out{};
  constexpr int kAx = 26;
  constexpr int kAng = 20;

  const auto bm = bulletMat(is_right);
  const double r0 = (0.5 * cfg_.caliber_mm * 1e-3) * kVisScale;
  const double len0 = (cfg_.caliber_mm * 3.70e-3) * kVisScale;
  const double crush = is_right ? r_crush_ : l_crush_;
  const double mush = is_right ? r_mush_ : l_mush_;
  const double dir = is_right ? -1.0 : +1.0;  // Nose points along +X for left, -X for right!
  const double len_now = len0 * (1.0 - 0.56 * crush);

  // Base metallic color: gleaming copper jacket / dark grey lead / charcoal tungsten AP!
  float br = 0.84f, bg = 0.52f, bb = 0.28f;  // Copper FMJ jacket
  if (bm.soft_lead) {
    br = 0.54f; bg = 0.57f; bb = 0.62f;      // Cast Crimean Minie lead
  } else if (bm.hard_tungsten) {
    br = 0.28f; bg = 0.32f; bb = 0.38f;      // Black-tip sintered tungsten AP
  }

  for (int i = 0; i <= kAx; ++i) {
    const double u = static_cast<double>(i) / static_cast<double>(kAx);  // 0 = boat-tail base, 1 = nose tip!
    const double x_loc = dir * ((u - 0.5) * len_now);

    // Classic spitzer ogive + cannelure + boat-tail profile
    double prof_r = 1.0;
    if (u < 0.14) {
      prof_r = 0.84 + 0.16 * (u / 0.14);  // Boat-tail taper
    } else if (u > 0.52) {
      const double s = (u - 0.52) / 0.48;
      prof_r = std::sqrt(std::max(0.015, 1.0 - s * s * 0.96));  // Tangential spitzer ogive
    }
    if (bm.soft_lead && u > 0.18 && u < 0.50) {
      // Classic Minie ball lubrication grooves!
      prof_r *= (1.0 - 0.08 * std::pow(std::sin((u - 0.18) * 30.0), 2.0));
    }

    // Live Taylor mushroom flaring near the crushed nose (u -> 1.0)!
    const double nose_w = std::pow(std::max(0.0, (u - 0.42) / 0.58), 1.65);
    const double r_flare = r0 * (prof_r * (1.0 - 0.55 * crush * nose_w) + (mush - 1.0) * nose_w * 1.15);
    const double r_final = (i == kAx) ? (crush > 0.08 ? r_flare * 0.95 : 0.002) : std::max(0.003, r_flare);

    for (int j = 0; j <= kAng; ++j) {
      const double ang = (2.0 * kPiB * static_cast<double>(j)) / static_cast<double>(kAng);
      // Organic scalloped rosette folds around the mushroomed rim!
      const double scallop = 1.0 + 0.09 * crush * nose_w * std::sin(ang * 7.0 + (is_right ? 1.2 : 0.0));
      const double rad = r_final * scallop;
      const double cy = std::sin(ang), cz = std::cos(ang);

      out.positions.push_back(static_cast<float>(x_loc));
      out.positions.push_back(static_cast<float>(rad * cy));
      out.positions.push_back(static_cast<float>(rad * cz));
      out.normals.push_back(static_cast<float>(dir * 0.25 * nose_w));
      out.normals.push_back(static_cast<float>(cy));
      out.normals.push_back(static_cast<float>(cz));
      out.uvs.push_back(static_cast<float>(u));
      out.uvs.push_back(static_cast<float>(j) / static_cast<float>(kAng));

      // Adiabatic plastic heating glow right at the crushed impact nose!
      const float hot = static_cast<float>(std::clamp(nose_w * crush * (summary_.interface_temp_k / 1450.0), 0.0, 1.0));
      float cr = br * (1.0f - hot) + 1.00f * hot;
      float cg = bg * (1.0f - hot) + (hot > 0.65f ? 0.88f : 0.42f) * hot;
      float cb = bb * (1.0f - hot) + (hot > 0.75f ? 0.45f : 0.08f) * hot;
      if (bm.hard_tungsten && u > 0.78 && hot < 0.2f) { cr = 0.12f; cg = 0.13f; cb = 0.16f; }  // Black AP tip
      out.colors.push_back(cr); out.colors.push_back(cg); out.colors.push_back(cb);
    }
  }
  const std::uint32_t st = static_cast<std::uint32_t>(kAng + 1);
  for (int i = 0; i < kAx; ++i) {
    for (int j = 0; j < kAng; ++j) {
      const std::uint32_t a = static_cast<std::uint32_t>(i) * st + static_cast<std::uint32_t>(j);
      const std::uint32_t b = a + 1u, c = a + st, d = c + 1u;
      if (is_right) {
        out.indices.push_back(a); out.indices.push_back(d); out.indices.push_back(c);
        out.indices.push_back(a); out.indices.push_back(b); out.indices.push_back(d);
      } else {
        out.indices.push_back(a); out.indices.push_back(c); out.indices.push_back(d);
        out.indices.push_back(a); out.indices.push_back(d); out.indices.push_back(b);
      }
    }
  }
  return out;
}

BulletColMeshData BulletCollision3DSolver::buildCoronaDiskMesh() const {
  // Glowing scalloped 360-deg radial molten lead/copper splash corona disc right at the impact plane!
  BulletColMeshData out{};
  if (!summary_.collided || corona_r_m_ < 0.04) return out;
  constexpr int kSeg = 32;
  const double cx = 0.5 * (lx_ + rx_);
  const double cy = 0.5 * (ly_ + ry_);
  const double r_in = (0.5 * cfg_.caliber_mm * 1e-3) * kVisScale * 0.85;
  const double r_out = std::max(r_in + 0.04, corona_r_m_);

  for (int j = 0; j <= kSeg; ++j) {
    const double ang = (2.0 * kPiB * static_cast<double>(j)) / static_cast<double>(kSeg);
    const double lobe = 1.0 + 0.22 * std::sin(ang * 9.0) + 0.11 * std::cos(ang * 15.0);
    const double y_in = cy + r_in * std::sin(ang), z_in = r_in * std::cos(ang);
    const double y_out = cy + r_out * lobe * std::sin(ang), z_out = r_out * lobe * std::cos(ang);
    const double x_wobble = 0.025 * std::sin(ang * 5.0);

    out.positions.push_back(static_cast<float>(cx));
    out.positions.push_back(static_cast<float>(y_in));
    out.positions.push_back(static_cast<float>(z_in));
    out.normals.push_back(1.0f); out.normals.push_back(0.0f); out.normals.push_back(0.0f);
    out.uvs.push_back(0.0f); out.uvs.push_back(static_cast<float>(j) / static_cast<float>(kSeg));
    out.colors.push_back(1.0f); out.colors.push_back(0.92f); out.colors.push_back(0.55f);

    out.positions.push_back(static_cast<float>(cx + x_wobble));
    out.positions.push_back(static_cast<float>(y_out));
    out.positions.push_back(static_cast<float>(z_out));
    out.normals.push_back(1.0f); out.normals.push_back(0.0f); out.normals.push_back(0.0f);
    out.uvs.push_back(1.0f); out.uvs.push_back(static_cast<float>(j) / static_cast<float>(kSeg));
    const bool lead = (cfg_.preset == BulletColPresetKind::CrimeanLeadFusion);
    out.colors.push_back(lead ? 0.72f : 0.96f);
    out.colors.push_back(lead ? 0.70f : 0.45f);
    out.colors.push_back(lead ? 0.68f : 0.14f);
  }
  for (int j = 0; j < kSeg; ++j) {
    const std::uint32_t a = static_cast<std::uint32_t>(j * 2);
    out.indices.push_back(a); out.indices.push_back(a + 1u); out.indices.push_back(a + 3u);
    out.indices.push_back(a); out.indices.push_back(a + 3u); out.indices.push_back(a + 2u);
  }
  return out;
}

std::string BulletCollision3DSolver::statusJson() const {
  std::ostringstream os;
  os << std::fixed << std::setprecision(1)
     << "{"
     << "\"sim_time_us\":" << summary_.sim_time_us << ","
     << "\"preset_name\":\"" << summary_.preset_name << "\","
     << "\"regime_code\":\"" << summary_.regime_code << "\","
     << "\"closing_speed_ms\":" << summary_.closing_speed_ms << ","
     << "\"com_energy_j\":" << summary_.com_energy_j << ","
     << "\"hugoniot_pressure_gpa\":" << std::setprecision(2) << summary_.hugoniot_pressure_gpa << ","
     << std::setprecision(0)
     << "\"interface_temp_k\":" << summary_.interface_temp_k << ","
     << "\"melt_temp_k\":" << summary_.melt_temp_k << ","
     << std::setprecision(2)
     << "\"left_mushroom_ratio\":" << summary_.left_mushroom_ratio << ","
     << "\"right_mushroom_ratio\":" << summary_.right_mushroom_ratio << ","
     << std::setprecision(1)
     << "\"deflection_deg\":" << summary_.deflection_deg << ","
     << "\"spin_rate_krad_s\":" << summary_.spin_rate_krad_s << ","
     << "\"corona_radius_mm\":" << summary_.corona_radius_mm << ","
     << "\"splash_count\":" << summary_.splash_count << ","
     << "\"collided\":" << (summary_.collided ? "true" : "false") << ","
     << "\"fused_weld\":" << (summary_.fused_weld ? "true" : "false") << ","
     << "\"outcome\":\"" << summary_.outcome << "\""
     << "}";
  return os.str();
}

std::string BulletCollision3DSolver::energyJson() const {
  std::ostringstream os;
  os << std::fixed << std::setprecision(1)
     << "{\"plastic\":" << summary_.plastic_work_pct
     << ",\"splash\":" << summary_.splash_ke_pct
     << ",\"residual\":" << summary_.residual_ke_pct
     << ",\"temp_k\":" << summary_.interface_temp_k
     << ",\"melt_k\":" << summary_.melt_temp_k << "}";
  return os.str();
}

}  // namespace ms
