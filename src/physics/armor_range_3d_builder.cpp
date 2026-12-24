// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/armor_range_3d_builder.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace ms {

namespace {

constexpr double kPi = 3.14159265358979323846;

struct LayerMatProps {
  double rho_kg_m3;
  double rha_eff_ke;    // Mass/thickness efficiency vs KE rod relative to RHA
  double rha_eff_ce;    // Efficiency vs HEAT shaped charge jet
  double yield_gpa;
  double c_sound_m_s;
};

LayerMatProps layerProps(ArmorLayerMaterial m) noexcept {
  switch (m) {
    case ArmorLayerMaterial::RhaSteel: return {7850.0, 1.00, 1.00, 0.95, 5960.0};
    case ArmorLayerMaterial::HhaSteel: return {7850.0, 1.18, 1.05, 1.42, 5920.0};
    case ArmorLayerMaterial::SicCeramic: return {3210.0, 1.55, 1.85, 4.20, 11800.0};
    case ArmorLayerMaterial::B4cCeramic: return {2510.0, 1.72, 1.95, 4.60, 13400.0};
    case ArmorLayerMaterial::NeraSandwich: return {4200.0, 1.12, 2.25, 0.72, 4100.0};
    case ArmorLayerMaterial::EraExplosive: return {5600.0, 1.65, 3.60, 1.15, 5200.0};
    case ArmorLayerMaterial::Ti6Al4V: return {4430.0, 0.96, 1.08, 1.02, 6100.0};
    case ArmorLayerMaterial::UhmwpeDyneema: return {970.0, 0.78, 0.65, 0.42, 3400.0};
    case ArmorLayerMaterial::BallisticGlass: return {2500.0, 0.48, 0.55, 0.65, 5640.0};
    case ArmorLayerMaterial::UhpcConcrete: return {2520.0, 0.34, 0.42, 0.18, 4450.0};
    case ArmorLayerMaterial::AirGap: return {1.2, 0.03, 0.28, 0.001, 343.0};
  }
  return {7850.0, 1.0, 1.0, 0.95, 5960.0};
}

}  // namespace

ArmorLayerMaterial parseArmorLayerMaterial(std::string_view name) noexcept {
  if (name == "hha" || name == "HHA") return ArmorLayerMaterial::HhaSteel;
  if (name == "sic" || name == "SiC") return ArmorLayerMaterial::SicCeramic;
  if (name == "b4c" || name == "B4C") return ArmorLayerMaterial::B4cCeramic;
  if (name == "nera" || name == "NERA") return ArmorLayerMaterial::NeraSandwich;
  if (name == "era" || name == "ERA") return ArmorLayerMaterial::EraExplosive;
  if (name == "ti" || name == "ti64" || name == "Ti6Al4V") return ArmorLayerMaterial::Ti6Al4V;
  if (name == "uhmwpe" || name == "dyneema") return ArmorLayerMaterial::UhmwpeDyneema;
  if (name == "glass" || name == "ballistic_glass") return ArmorLayerMaterial::BallisticGlass;
  if (name == "uhpc" || name == "concrete") return ArmorLayerMaterial::UhpcConcrete;
  if (name == "air" || name == "airgap" || name == "gap") return ArmorLayerMaterial::AirGap;
  return ArmorLayerMaterial::RhaSteel;
}

ArmorProjectileType parseArmorProjectileType(std::string_view name) noexcept {
  if (name == "9mm" || name == "pistol") return ArmorProjectileType::Pistol9mmFmj;
  if (name == "762" || name == "7.62" || name == "rifle") return ArmorProjectileType::Rifle762Ap;
  if (name == "127" || name == "12.7" || name == "50cal") return ArmorProjectileType::Heavy127Api;
  if (name == "30mm" || name == "apds") return ArmorProjectileType::AutoCannon30Apds;
  if (name == "120wha" || name == "wha") return ArmorProjectileType::Tank120WhaApfsds;
  if (name == "heat" || name == "atgm" || name == "tandem") return ArmorProjectileType::TandemHeatAtgm;
  if (name == "155mm" || name == "hefrag") return ArmorProjectileType::Artillery155HeFrag;
  return ArmorProjectileType::Tank120DuApfsds;
}

const char* armorLayerMaterialName(ArmorLayerMaterial mat) noexcept {
  switch (mat) {
    case ArmorLayerMaterial::RhaSteel: return "RHA Steel";
    case ArmorLayerMaterial::HhaSteel: return "HHA Plate";
    case ArmorLayerMaterial::SicCeramic: return "SiC Ceramic";
    case ArmorLayerMaterial::B4cCeramic: return "B4C Ceramic";
    case ArmorLayerMaterial::NeraSandwich: return "NERA Chobham";
    case ArmorLayerMaterial::EraExplosive: return "ERA Brick";
    case ArmorLayerMaterial::Ti6Al4V: return "Ti-6Al-4V";
    case ArmorLayerMaterial::UhmwpeDyneema: return "UHMWPE Dyneema";
    case ArmorLayerMaterial::BallisticGlass: return "Ballistic Glass";
    case ArmorLayerMaterial::UhpcConcrete: return "UHPC Concrete";
    case ArmorLayerMaterial::AirGap: return "Air Gap";
  }
  return "RHA Steel";
}

const char* armorProjectileName(ArmorProjectileType proj) noexcept {
  switch (proj) {
    case ArmorProjectileType::Pistol9mmFmj: return "9x19mm FMJ";
    case ArmorProjectileType::Rifle762Ap: return "7.62x51mm M993 AP";
    case ArmorProjectileType::Heavy127Api: return "12.7x99mm M903 SLAP";
    case ArmorProjectileType::AutoCannon30Apds: return "30mm APFSDS";
    case ArmorProjectileType::Tank120WhaApfsds: return "120mm DM53 WHA APFSDS";
    case ArmorProjectileType::Tank120DuApfsds: return "120mm M829A4 DU APFSDS";
    case ArmorProjectileType::TandemHeatAtgm: return "152mm Tandem HEAT ATGM";
    case ArmorProjectileType::Artillery155HeFrag: return "155mm HE-FRAG Shell";
  }
  return "120mm M829A4 DU APFSDS";
}

std::vector<ArmorRangeLayerSpec> defaultArmorPresetLayers(int preset_id) {
  switch (preset_id) {
    case 1:  // NIJ Level IV Personal Body Armor Plate
      return {
          {ArmorLayerMaterial::B4cCeramic, 11.0},
          {ArmorLayerMaterial::UhmwpeDyneema, 16.0},
          {ArmorLayerMaterial::Ti6Al4V, 4.0},
      };
    case 2:  // Heavy ERA + HHA + SiC + RHA Tank Turret
      return {
          {ArmorLayerMaterial::EraExplosive, 48.0},
          {ArmorLayerMaterial::AirGap, 35.0},
          {ArmorLayerMaterial::HhaSteel, 60.0},
          {ArmorLayerMaterial::SicCeramic, 85.0},
          {ArmorLayerMaterial::RhaSteel, 210.0},
      };
    case 3:  // Transparent Ballistic Glass + UHPC Fortified Wall
      return {
          {ArmorLayerMaterial::BallisticGlass, 45.0},
          {ArmorLayerMaterial::AirGap, 20.0},
          {ArmorLayerMaterial::UhpcConcrete, 180.0},
          {ArmorLayerMaterial::RhaSteel, 25.0},
      };
    default:  // 0: Modern MBT Chobham Composite Array
      return {
          {ArmorLayerMaterial::HhaSteel, 40.0},
          {ArmorLayerMaterial::SicCeramic, 70.0},
          {ArmorLayerMaterial::NeraSandwich, 65.0},
          {ArmorLayerMaterial::AirGap, 30.0},
          {ArmorLayerMaterial::RhaSteel, 185.0},
      };
  }
}

double ArmorRange3DBuilder::analyticalLanzOdermattRhaMm(
    double l_rod_mm,
    double d_rod_mm,
    double rho_p_kg_m3,
    double v_m_s,
    double obliquity_deg,
    double bhn_target) noexcept {
  // Lanz & Odermatt (2000) semi-empirical long-rod penetration equation into RHA
  const double l = std::max(10.0, l_rod_mm);
  const double d = std::max(3.0, d_rod_mm);
  const double ld = std::clamp(l / d, 2.0, 40.0);
  const double rho_p = std::clamp(rho_p_kg_m3, 7000.0, 20000.0);
  const double rho_t = 7850.0;
  const double v_km = std::clamp(v_m_s * 1e-3, 0.25, 3.5);
  const double theta = std::clamp(obliquity_deg, 0.0, 72.0) * (kPi / 180.0);
  const double cos_m = std::pow(std::max(0.25, std::cos(theta)), 0.775);  // Perpendicular RHA plate obliquity law
  const double f_ld = std::tanh(0.283 + 0.0656 * ld);
  // Characteristic critical velocity squared c_s (km/s)^2 calibrated to Odermatt (2000) for RHA target BHN
  const double uts_mpa = std::clamp(bhn_target, 180.0, 600.0) * 3.35;
  const double c_sq = (0.55 + 0.00055 * uts_mpa) * (17600.0 / rho_p);
  const double p_over_l = 0.921 * f_ld * std::sqrt(rho_p / rho_t) * std::exp(-c_sq / (v_km * v_km));
  return std::max(0.0, l * p_over_l * cos_m);
}

double ArmorRange3DBuilder::analyticalCeramicDwellUs(
    double ceramic_thickness_mm,
    double c_sound_m_s,
    double v_impact_m_s) noexcept {
  // Elastic longitudinal wave transit + shear cone nucleation time before defeat (Lundberg et al.)
  const double h_m = std::max(0.002, ceramic_thickness_mm * 1e-3);
  const double c_l = std::max(3000.0, c_sound_m_s);
  const double v = std::max(200.0, v_impact_m_s);
  const double t_wave_s = (2.0 * h_m) / c_l;
  const double v_crit = 1550.0;
  const double factor = std::clamp(1.85 * std::exp(-std::max(0.0, v - 900.0) / v_crit), 0.35, 3.2);
  return t_wave_s * factor * 1.0e6;
}

ArmorRange3DBuilder::ArmorRange3DBuilder(const ArmorRangeConfig& cfg) {
  configure(cfg);
}

void ArmorRange3DBuilder::configure(const ArmorRangeConfig& cfg) {
  cfg_ = cfg;
  if (cfg_.layers.empty()) {
    cfg_.layers = defaultArmorPresetLayers(cfg_.preset_id);
  }
  if (cfg_.layers.size() > 6) {
    cfg_.layers.resize(6);
  }
  reset();
}

void ArmorRange3DBuilder::setCustomStack(const std::vector<ArmorRangeLayerSpec>& layers) {
  cfg_.preset_id = 4;
  cfg_.layers = layers;
  if (cfg_.layers.empty()) cfg_.layers = defaultArmorPresetLayers(0);
  if (cfg_.layers.size() > 6) cfg_.layers.resize(6);
  reset();
}

void ArmorRange3DBuilder::initProjectileProps() {
  is_shaped_charge_ = false;
  switch (cfg_.projectile) {
    case ArmorProjectileType::Pistol9mmFmj:
      proj_v0_m_s_ = 380.0; proj_len_m_ = 0.016; proj_diam_m_ = 0.009; proj_rho_ = 11340.0; break;
    case ArmorProjectileType::Rifle762Ap:
      proj_v0_m_s_ = 850.0; proj_len_m_ = 0.032; proj_diam_m_ = 0.0076; proj_rho_ = 14800.0; break;
    case ArmorProjectileType::Heavy127Api:
      proj_v0_m_s_ = 890.0; proj_len_m_ = 0.056; proj_diam_m_ = 0.0127; proj_rho_ = 15500.0; break;
    case ArmorProjectileType::AutoCannon30Apds:
      proj_v0_m_s_ = 1120.0; proj_len_m_ = 0.140; proj_diam_m_ = 0.018; proj_rho_ = 17600.0; break;
    case ArmorProjectileType::Tank120WhaApfsds:
      proj_v0_m_s_ = 1680.0; proj_len_m_ = 0.620; proj_diam_m_ = 0.025; proj_rho_ = 17600.0; break;
    case ArmorProjectileType::Tank120DuApfsds:
      proj_v0_m_s_ = 1650.0; proj_len_m_ = 0.650; proj_diam_m_ = 0.024; proj_rho_ = 19050.0; break;
    case ArmorProjectileType::TandemHeatAtgm:
      proj_v0_m_s_ = 8200.0; proj_len_m_ = 0.550; proj_diam_m_ = 0.014; proj_rho_ = 8960.0;
      is_shaped_charge_ = true; break;
    case ArmorProjectileType::Artillery155HeFrag:
      proj_v0_m_s_ = 1420.0; proj_len_m_ = 0.240; proj_diam_m_ = 0.055; proj_rho_ = 7850.0; break;
  }
  if (cfg_.velocity_override_m_s > 50.0) {
    proj_v0_m_s_ = std::clamp(cfg_.velocity_override_m_s, 100.0, 9500.0);
  }
  proj_vel_m_s_ = proj_v0_m_s_;
}

void ArmorRange3DBuilder::reset() {
  time_us_ = 0.0;
  rng_state_ = 0x51a7c3u;
  shards_.clear();
  initProjectileProps();
  layers_.clear();

  const double theta = std::clamp(cfg_.obliquity_deg, 0.0, 68.0) * (kPi / 180.0);
  const double inv_cos = 1.0 / std::max(0.32, std::cos(theta));

  double cur_x = 0.0;
  double rha_eq_mm = 0.0;
  double areal_kg_m2 = 0.0;
  total_dwell_us_ = 0.0;

  for (const auto& sp : cfg_.layers) {
    const double th_mm = std::clamp(sp.thickness_mm, 2.0, 450.0);
    const double th_m = th_mm * 1e-3;
    const auto p = layerProps(sp.material);
    ArmorLayerState st{};
    st.material = sp.material;
    st.x0_m = cur_x;
    st.thickness_m = th_m;
    layers_.push_back(st);
    cur_x += th_m;

    const double los_mm = th_mm * inv_cos;
    rha_eq_mm += los_mm * (is_shaped_charge_ ? p.rha_eff_ce : p.rha_eff_ke);
    areal_kg_m2 += p.rho_kg_m3 * th_m;
    if (sp.material == ArmorLayerMaterial::SicCeramic || sp.material == ArmorLayerMaterial::B4cCeramic) {
      total_dwell_us_ += analyticalCeramicDwellUs(th_mm, p.c_sound_m_s, proj_v0_m_s_);
    }
  }
  stack_start_x_ = 0.0;
  stack_end_x_ = std::max(0.02, cur_x);
  proj_x_m_ = -0.18;
  dwell_rem_us_ = total_dwell_us_;

  double pred_pen = 0.0;
  if (is_shaped_charge_) {
    pred_pen = 960.0 * std::pow(proj_v0_m_s_ / 8200.0, 0.9);
  } else if (proj_len_m_ >= 0.12) {
    pred_pen = analyticalLanzOdermattRhaMm(
        proj_len_m_ * 1000.0, proj_diam_m_ * 1000.0, proj_rho_, proj_v0_m_s_, cfg_.obliquity_deg, 300.0);
  } else {
    // Small arms / autocannon Demarre scaling
    pred_pen = 18.0 * std::pow(proj_v0_m_s_ / 850.0, 1.42) * (proj_diam_m_ / 0.0076) * (proj_rho_ / 14800.0);
  }

  summary_ = {};
  summary_.proj_x_m = proj_x_m_;
  summary_.proj_len_m = proj_len_m_;
  summary_.proj_vel_m_s = proj_vel_m_s_;
  summary_.total_rha_equiv_mm = rha_eq_mm;
  summary_.predicted_pen_mm = pred_pen;
  summary_.areal_density_kg_m2 = areal_kg_m2;
  summary_.dwell_time_us = total_dwell_us_;
  summary_.status = "IN FLIGHT";
}

void ArmorRange3DBuilder::spawnSpallBurst(
    double x, double y, double z, double speed, int count, int kind, double temp_k) {
  auto nextRnd = [&]() -> double {
    rng_state_ = rng_state_ * 1664525u + 1013904223u;
    return static_cast<double>(rng_state_ & 0x00ffffffu) / static_cast<double>(0x01000000u);
  };
  for (int i = 0; i < count && shards_.size() < 260u; ++i) {
    const double ang = nextRnd() * 2.0 * kPi;
    const double cone = 0.18 + 0.72 * nextRnd();
    ArmorShard3D sh{};
    sh.x = x;
    sh.y = y + (nextRnd() - 0.5) * 0.03;
    sh.z = z + (nextRnd() - 0.5) * 0.03;
    sh.vx = speed * (0.45 + 0.55 * nextRnd());
    sh.vy = std::abs(speed) * cone * std::sin(ang);
    sh.vz = std::abs(speed) * cone * std::cos(ang);
    sh.size_m = (kind == 3) ? 0.032 : (0.007 + 0.011 * nextRnd());
    sh.temp_k = temp_k * (0.78 + 0.32 * nextRnd());
    sh.kind = kind;
    shards_.push_back(sh);
  }
}

ArmorRangeSummary ArmorRange3DBuilder::step(double dt_us) {
  const double dt_u = std::clamp(dt_us, 1.0, 120.0);
  const double dt_s = dt_u * 1.0e-6;
  time_us_ += dt_u;

  // Update shards/spall particles
  for (auto& sh : shards_) {
    sh.x += sh.vx * dt_s;
    sh.y += sh.vy * dt_s;
    sh.z += sh.vz * dt_s;
    sh.vy -= 9.81 * dt_s;
    sh.temp_k = std::max(320.0, sh.temp_k - 1400.0 * dt_s);
  }

  if (!summary_.stopped && !summary_.perforated) {
    const double theta = std::clamp(cfg_.obliquity_deg, 0.0, 68.0) * (kPi / 180.0);
    const double inv_cos = 1.0 / std::max(0.32, std::cos(theta));

    // Advance projectile nose
    const double v_eff = std::max(0.0, proj_vel_m_s_);
    double dx = v_eff * dt_s;

    // Check which layer the nose is inside
    ArmorLayerState* active = nullptr;
    for (auto& ly : layers_) {
      if (proj_x_m_ >= ly.x0_m && proj_x_m_ < ly.x0_m + ly.thickness_m) {
        active = &ly;
        break;
      }
    }

    if (active != nullptr) {
      const auto p = layerProps(active->material);
      // Hydrodynamic Tate-Alekseevskii interface pressure P = 0.5 * rho_p * v^2 / 1e9 [GPa]
      const double p_gpa = 0.5 * proj_rho_ * v_eff * v_eff * 1.0e-9;
      summary_.peak_pressure_gpa = std::max(summary_.peak_pressure_gpa, p_gpa);

      if (active->material == ArmorLayerMaterial::EraExplosive && !active->era_detonated) {
        active->era_detonated = true;
        active->damage_01 = 1.0;
        active->temp_c = 1850.0;
        spawnSpallBurst(proj_x_m_, 0.04, 0.0, -480.0, 18, 3, 2200.0);
        spawnSpallBurst(proj_x_m_, 0.0, 0.0, -820.0, 22, 2, 2400.0);
      }

      if ((active->material == ArmorLayerMaterial::SicCeramic || active->material == ArmorLayerMaterial::B4cCeramic) &&
          dwell_rem_us_ > 0.0) {
        dwell_rem_us_ = std::max(0.0, dwell_rem_us_ - dt_u);
        dx *= 0.14;  // Interface dwell arrests forward advance while projectile erodes!
        proj_len_m_ = std::max(0.015, proj_len_m_ - v_eff * dt_s * 0.52);
        active->damage_01 = std::min(1.0, active->damage_01 + dt_u * 0.018);
        active->temp_c = std::min(1650.0, active->temp_c + 240.0 * (dt_u / 15.0));
        spawnSpallBurst(proj_x_m_, 0.0, 0.0, -340.0, 5, 0, 1100.0);
      } else {
        const double rha_fac = (is_shaped_charge_ ? p.rha_eff_ce : p.rha_eff_ke) * inv_cos;
        // Energy deceleration calibrated against Lanz-Odermatt predicted penetration
        const double pen_cap_m = std::max(0.008, summary_.predicted_pen_mm * 1e-3);
        const double drag_frac = (dx * rha_fac) / pen_cap_m;
        proj_vel_m_s_ = std::max(0.0, proj_vel_m_s_ * std::sqrt(std::max(0.0, 1.0 - drag_frac * 0.96)));
        if (active->material != ArmorLayerMaterial::AirGap) {
          proj_len_m_ = std::max(0.012, proj_len_m_ - dx * (is_shaped_charge_ ? 0.18 : 0.42));
          active->eroded_m = std::min(active->thickness_m, active->eroded_m + dx);
          active->damage_01 = std::clamp(active->eroded_m / std::max(1e-4, active->thickness_m), 0.0, 1.0);
          active->temp_c = std::min(1950.0, active->temp_c + 160.0 * (dt_u / 15.0));
          const int sk = (active->material == ArmorLayerMaterial::SicCeramic || active->material == ArmorLayerMaterial::B4cCeramic ||
                          active->material == ArmorLayerMaterial::BallisticGlass) ? 0 : 2;
          spawnSpallBurst(proj_x_m_, 0.0, 0.0, -0.35 * v_eff, 4, sk, 1650.0);
        }
      }
      if (proj_x_m_ + dx >= active->x0_m + active->thickness_m) {
        active->perforated = true;
      }
    }

    proj_x_m_ += dx;
    summary_.penetrated_mm = std::max(0.0, std::min(stack_end_x_, proj_x_m_ - stack_start_x_) * 1000.0);

    if (proj_x_m_ >= stack_end_x_) {
      summary_.perforated = true;
      summary_.residual_vel_m_s = proj_vel_m_s_;
      summary_.status = "PERFORATED + SPALL CONE";
      spawnSpallBurst(stack_end_x_ + 0.01, 0.0, 0.0, std::max(180.0, proj_vel_m_s_ * 0.62), 36, 1, 1450.0);
      spawnSpallBurst(stack_end_x_ + 0.01, 0.0, 0.0, std::max(260.0, proj_vel_m_s_ * 0.85), 24, 2, 2300.0);
    } else if (proj_vel_m_s_ < 45.0 || proj_len_m_ <= 0.014) {
      summary_.stopped = true;
      summary_.residual_vel_m_s = 0.0;
      summary_.status = "DEFEATED / ARRESTED";
      spawnSpallBurst(proj_x_m_, 0.0, 0.0, -180.0, 14, 2, 1350.0);
    } else if (proj_x_m_ >= 0.0) {
      summary_.status = (dwell_rem_us_ > 0.0) ? "CERAMIC INTERFACE DWELL" : "PENETRATING ARMOR";
    }
  } else if (summary_.perforated) {
    proj_x_m_ = std::min(stack_end_x_ + 0.42, proj_x_m_ + std::max(60.0, summary_.residual_vel_m_s) * dt_s);
  }

  summary_.sim_time_us = time_us_;
  summary_.proj_x_m = proj_x_m_;
  summary_.proj_len_m = proj_len_m_;
  summary_.proj_vel_m_s = proj_vel_m_s_;
  summary_.spall_count = static_cast<int>(shards_.size());
  return summary_;
}

std::string ArmorRange3DBuilder::statusJson() const {
  char buf[768];
  std::snprintf(
      buf,
      sizeof(buf),
      "{\"projectile\":\"%s\",\"layers\":%zu,\"obliquity_deg\":%.1f,\"sim_time_us\":%.1f,"
      "\"proj_vel_m_s\":%.1f,\"residual_vel_m_s\":%.1f,\"rha_equiv_mm\":%.1f,"
      "\"predicted_pen_mm\":%.1f,\"penetrated_mm\":%.1f,\"areal_density_kg_m2\":%.1f,"
      "\"peak_pressure_gpa\":%.2f,\"dwell_time_us\":%.2f,\"spall_count\":%d,"
      "\"perforated\":%s,\"stopped\":%s,\"status\":\"%s\"}",
      armorProjectileName(cfg_.projectile),
      layers_.size(),
      cfg_.obliquity_deg,
      summary_.sim_time_us,
      summary_.proj_vel_m_s,
      summary_.residual_vel_m_s,
      summary_.total_rha_equiv_mm,
      summary_.predicted_pen_mm,
      summary_.penetrated_mm,
      summary_.areal_density_kg_m2,
      summary_.peak_pressure_gpa,
      summary_.dwell_time_us,
      summary_.spall_count,
      summary_.perforated ? "true" : "false",
      summary_.stopped ? "true" : "false",
      summary_.status.c_str());
  return std::string(buf);
}

}  // namespace ms
