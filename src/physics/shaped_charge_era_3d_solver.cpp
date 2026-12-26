// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/shaped_charge_era_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ms {

namespace {
constexpr double kPiS = 3.14159265358979323846;
constexpr double kDegToRadS = kPiS / 180.0;
}  // namespace

ShapedChargePreset parseShapedChargePreset(std::string_view name) noexcept {
  if (name == "heat_tandem_atgm" || name == "tandem") return ShapedChargePreset::HeatTandemAtgm;
  if (name == "efp_tantalum" || name == "efp") return ShapedChargePreset::EfpTantalum;
  if (name == "custom_cone" || name == "custom") return ShapedChargePreset::CustomCone;
  return ShapedChargePreset::HeatPg7v;
}

ShapedArmorArrayKind parseShapedArmorArrayKind(std::string_view name) noexcept {
  if (name == "monolithic_rha" || name == "rha") return ShapedArmorArrayKind::MonolithicRha;
  if (name == "chobham_ceramic" || name == "chobham") return ShapedArmorArrayKind::ChobhamCeramic;
  if (name == "nera_bulging" || name == "nera") return ShapedArmorArrayKind::NeraBulging;
  if (name == "spaced_whipple" || name == "spaced") return ShapedArmorArrayKind::SpacedWhipple;
  return ShapedArmorArrayKind::EraKontakt5;
}

ShapedChargeEra3DSolver::ShapedChargeEra3DSolver(const ShapedChargeConfig& cfg) {
  configure(cfg);
}

double ShapedChargeEra3DSolver::nextRand() noexcept {
  rng_ = rng_ * 1664525u + 1013904223u;
  return static_cast<double>((rng_ >> 8) & 0xFFFFFFu) / 16777216.0;
}

double ShapedChargeEra3DSolver::visArmorThicknessM() const noexcept {
  return std::clamp(cfg_.armor_thickness_mm * 1e-3 * 1.18, 0.14, 0.72);
}

double ShapedChargeEra3DSolver::visChargeRadiusM() const noexcept {
  return std::clamp(cfg_.caliber_mm * 1e-3 * 0.92, 0.062, 0.155);
}

double ShapedChargeEra3DSolver::visChargeLengthM() const noexcept {
  const double r = visChargeRadiusM();
  return eval_.is_efp_regime ? (r * 2.1) : (r * 3.15);
}

double ShapedChargeEra3DSolver::visWarheadBaseX() const noexcept {
  const bool has_front_module = (cfg_.armor_array != ShapedArmorArrayKind::MonolithicRha);
  const double front_target_x = has_front_module ? 0.06 : 0.62;
  const double standoff_vis = std::clamp(cfg_.standoff_calibers * visChargeRadiusM() * 0.82, 0.14, 0.96);
  return front_target_x - standoff_vis;
}

ShapedChargeEval ShapedChargeEra3DSolver::evaluatePoint(const ShapedChargeConfig& cfg) noexcept {
  ShapedChargeEval ev{};
  const double d_mm = std::clamp(cfg.caliber_mm, 60.0, 160.0);
  const double cone_deg = std::clamp(cfg.cone_angle_deg, 36.0, 150.0);
  const double so_d = std::clamp(cfg.standoff_calibers, 0.5, 8.0);
  const double t_mm = std::clamp(cfg.armor_thickness_mm, 120.0, 650.0);
  const double ob_rad = std::clamp(cfg.obliquity_deg, 0.0, 60.0) * kDegToRadS;

  ev.is_efp_regime = (cone_deg >= 102.0);
  ev.is_tandem = (cfg.preset == ShapedChargePreset::HeatTandemAtgm) && !ev.is_efp_regime;
  ev.standoff_mm = so_d * d_mm;
  ev.main_armor_los_mm = t_mm / std::max(0.45, std::cos(ob_rad));

  // Explosive CJ velocity & Gurney liner collapse speed (Comp B / Octol + Cu/Ta liner)
  const bool high_perf = (cfg.preset == ShapedChargePreset::HeatTandemAtgm ||
                          cfg.preset == ShapedChargePreset::EfpTantalum);
  ev.detonation_vel_ms = high_perf ? 8750.0 : 8420.0;
  ev.gurney_collapse_ms = high_perf ? 2950.0 : 2650.0;

  if (!ev.is_efp_regime) {
    // Exact Birkhoff-MacDougall-Pugh-Eichelberger-Rostoker (PER) unsteady conical liner collapse!
    const double alpha = 0.5 * cone_deg * kDegToRadS;
    const double delta = 2.0 * std::asin(std::clamp(ev.gurney_collapse_ms * std::cos(alpha) / (2.0 * ev.detonation_vel_ms), 0.05, 0.45));
    const double beta = std::clamp(alpha + delta, 0.25, 1.35);
    const double v_j_raw = ev.gurney_collapse_ms * (std::cos(0.5 * delta) + std::cos(beta - alpha)) / std::max(0.22, std::sin(beta));
    ev.jet_tip_vel_ms = std::clamp(v_j_raw * (high_perf ? 1.08 : 1.00), 4800.0, 10200.0);
    ev.jet_tail_vel_ms = std::clamp(ev.jet_tip_vel_ms * 0.27, 1600.0, 2900.0);
    ev.slug_vel_ms = std::clamp(ev.gurney_collapse_ms * std::tan(0.5 * beta), 520.0, 1280.0);
    ev.jet_mass_frac = std::clamp(std::sin(0.5 * beta) * std::sin(0.5 * beta), 0.12, 0.48);

    // Allison-Vitali jet particulation breakup time (scales with caliber D and copper ductility)
    ev.breakup_time_us = (1.18 + 0.012 * (cone_deg - 42.0)) * d_mm;

    // Non-monotonic standoff penetration curve (peaks at ~3.2 D, falls off due to particulation at long standoff!)
    const double cone_eff = std::exp(-std::pow((cone_deg - 44.0) / 36.0, 2.0));
    const double so_opt = 3.2;
    double so_mult = 1.0;
    if (so_d < so_opt) {
      so_mult = 0.62 + 0.38 * std::sin(0.5 * kPiS * (so_d / so_opt));
    } else {
      so_mult = std::max(0.38, std::exp(-0.145 * (so_d - so_opt)));
    }
    const double cd_ratio = high_perf ? 5.85 : 4.75;  // Precision copper ATGM ~5.85 D, PG-7V ~4.75 D
    ev.baseline_rha_pen_mm = d_mm * cd_ratio * (0.45 + 0.55 * cone_eff) * so_mult;
  } else {
    // Explosively Formed Penetrator (EFP): wide shallow tantalum/copper dish inverts into single coherent slug!
    const double dish_eff = std::exp(-std::pow((cone_deg - 134.0) / 32.0, 2.0));
    ev.jet_tip_vel_ms = std::clamp(2180.0 * (0.88 + 0.16 * dish_eff), 1750.0, 2550.0);
    ev.jet_tail_vel_ms = ev.jet_tip_vel_ms * 0.93;
    ev.slug_vel_ms = ev.jet_tip_vel_ms * 0.96;
    ev.jet_mass_frac = 0.94;
    ev.breakup_time_us = 9999.0;  // Monolithic coherent penetrator -- does NOT particulize!
    // EFP retains >92% penetration even at huge standoff (8 D -> 500 D!)
    const double so_mult = (so_d < 1.5) ? (0.76 + 0.16 * so_d) : (1.0 - 0.008 * std::max(0.0, so_d - 2.0));
    // Tantalum/Cu EFP achieves ~1.45-1.70 D RHA (huge hole diameter, immune to spaced/ERA defeat!)
    ev.baseline_rha_pen_mm = d_mm * (high_perf ? 1.65 : 1.38) * (0.65 + 0.35 * dish_eff) * so_mult;
  }

  // Multi-layer armor array interaction (Held ERA disruption, Chobham ceramic R_t, NERA bulging, Spaced breakup)
  double disrupt = 0.0;
  if (cfg.armor_array == ShapedArmorArrayKind::EraKontakt5) {
    if (ev.is_efp_regime) {
      disrupt = 0.24;  // Massive coherent EFP resists thin ERA flyer slicing!
    } else if (ev.is_tandem) {
      disrupt = 0.10;  // Precursor 45mm charge clears ERA flyer plates before main 152mm jet arrives!
    } else {
      disrupt = 0.64;  // Held oblique 15mm+8mm flying steel plates slice & scatter single HEAT jet!
    }
  } else if (cfg.armor_array == ShapedArmorArrayKind::ChobhamCeramic) {
    disrupt = ev.is_efp_regime ? 0.34 : 0.44;  // SiC/Al2O3 Hertzian comminution + Kevlar backing
  } else if (cfg.armor_array == ShapedArmorArrayKind::NeraBulging) {
    disrupt = ev.is_efp_regime ? 0.16 : 0.39;  // Elastomer-driven bulging steel plates destabilize jet tail
  } else if (cfg.armor_array == ShapedArmorArrayKind::SpacedWhipple) {
    if (ev.is_efp_regime) {
      disrupt = 0.06;  // Coherent EFP ignores air gap!
    } else {
      // Extra 400mm air gap pushes jet deep into particulation breakup zone!
      disrupt = std::clamp(0.32 + 0.04 * so_d, 0.32, 0.56);
    }
  }

  ev.array_disruption_pct = disrupt * 100.0;
  ev.effective_pen_mm = std::max(12.0, ev.baseline_rha_pen_mm * (1.0 - disrupt));
  ev.main_armor_perforated = (ev.effective_pen_mm > ev.main_armor_los_mm * 0.98);
  if (ev.main_armor_perforated) {
    const double excess = std::clamp((ev.effective_pen_mm - ev.main_armor_los_mm) / std::max(60.0, ev.effective_pen_mm), 0.05, 0.85);
    ev.residual_jet_vel_ms = ev.jet_tip_vel_ms * std::sqrt(excess);
  } else {
    ev.residual_jet_vel_ms = 0.0;
  }
  return ev;
}

void ShapedChargeEra3DSolver::configure(const ShapedChargeConfig& cfg) {
  cfg_ = cfg;
  cfg_.caliber_mm = std::clamp(cfg_.caliber_mm, 60.0, 160.0);
  cfg_.cone_angle_deg = std::clamp(cfg_.cone_angle_deg, 36.0, 150.0);
  cfg_.standoff_calibers = std::clamp(cfg_.standoff_calibers, 0.5, 8.0);
  cfg_.armor_thickness_mm = std::clamp(cfg_.armor_thickness_mm, 120.0, 650.0);
  cfg_.obliquity_deg = std::clamp(cfg_.obliquity_deg, 0.0, 60.0);
  eval_ = evaluatePoint(cfg_);
  reset();
}

void ShapedChargeEra3DSolver::reset() {
  launched_ = false;
  time_us_ = 0.0;
  precursor_fired_ = false;
  main_fired_ = false;
  behind_burst_fired_ = false;
  rng_ = 0x5EED103Au;
  segments_.clear();
  particles_.clear();
  particles_.reserve(640u);

  summary_ = ShapedChargeSummary{};
  summary_.caliber_mm = cfg_.caliber_mm;
  summary_.cone_angle_deg = cfg_.cone_angle_deg;
  summary_.standoff_calibers = cfg_.standoff_calibers;
  summary_.armor_thickness_mm = cfg_.armor_thickness_mm;
  summary_.obliquity_deg = cfg_.obliquity_deg;
  summary_.main_los_mm = eval_.main_armor_los_mm;
  summary_.jet_tip_vel_ms = eval_.jet_tip_vel_ms;
  summary_.slug_vel_ms = eval_.slug_vel_ms;
  summary_.breakup_time_us = eval_.breakup_time_us;
  summary_.max_pen_mm = eval_.effective_pen_mm;
  summary_.disruption_pct = eval_.array_disruption_pct;
  summary_.residual_vel_ms = eval_.residual_jet_vel_ms;
  summary_.warhead_base_x = visWarheadBaseX();
  summary_.armor_front_x = 0.62;
  summary_.armor_vis_thick_m = visArmorThicknessM();
  summary_.era_center_x = 0.10;
  summary_.det_front_x = summary_.warhead_base_x - visChargeLengthM();
  summary_.slug_x = summary_.warhead_base_x - 0.12;
  summary_.cutaway_section = cfg_.cutaway_section;
  summary_.regime_code = eval_.is_efp_regime ? "EFP_PENETRATOR"
                       : eval_.is_tandem     ? "TANDEM_HEAT"
                                             : "HEAT_JET";
  summary_.phase_label = "ARMED";
  summary_.outcome = "SHAPED CHARGE ARMED";
}

void ShapedChargeEra3DSolver::detonate() {
  reset();
  launched_ = true;
  summary_.phase_label = "DETONATION WAVE";
}

void ShapedChargeEra3DSolver::spawnBurst(double wx, double wy, double wz, int kind_mode,
                                         int n_sparks, int n_chunks, int n_smoke) {
  auto alloc = [&]() -> ShapedDebris3D* {
    if (particles_.size() < 640u) {
      particles_.push_back(ShapedDebris3D{});
      return &particles_.back();
    }
    for (auto& p : particles_) {
      if (!p.active) return &p;
    }
    return nullptr;
  };
  for (int i = 0; i < n_sparks; ++i) {
    auto* p = alloc();
    if (!p) break;
    *p = ShapedDebris3D{};
    p->x = wx + (nextRand() - 0.5) * 0.08;
    p->y = wy + (nextRand() - 0.5) * 0.08;
    p->z = wz + (nextRand() - 0.5) * 0.08;
    const double spd = (kind_mode == 2 ? 7.0 : 4.0) + 8.5 * nextRand();
    const double ang = nextRand() * 2.0 * kPiS;
    if (kind_mode == 2) {
      // High-velocity behind-armor spall & copper jet spray cone (+X)
      const double cone = (nextRand() - 0.5) * 0.72;
      p->vx = spd * std::cos(cone);
      p->vy = spd * std::sin(cone) * std::sin(ang);
      p->vz = spd * std::sin(cone) * std::cos(ang);
    } else if (kind_mode == 1) {
      // Oblique ERA blast & sliced copper sparks shooting upward-outward along flyer normal!
      p->vx = (nextRand() - 0.35) * spd * 0.9;
      p->vy = (0.35 + 0.85 * nextRand()) * spd;
      p->vz = (nextRand() - 0.5) * spd * 0.9;
    } else {
      // Splash back / radial crater sparks
      p->vx = -spd * (0.25 + 0.55 * nextRand());
      p->vy = std::sin(ang) * spd * 0.85;
      p->vz = std::cos(ang) * spd * 0.85;
    }
    p->scale = 0.045 + 0.045 * nextRand();
    p->max_age_s = 0.55 + 0.55 * nextRand();
    p->kind = (i % 3 == 0) ? 3 : 0;
    p->color_hex = (kind_mode == 1) ? 0xfbbf24u : 0xf97316u;
    p->active = true;
  }
  for (int i = 0; i < n_chunks; ++i) {
    auto* p = alloc();
    if (!p) break;
    *p = ShapedDebris3D{};
    p->x = wx + (nextRand() - 0.5) * 0.10;
    p->y = wy + (nextRand() - 0.5) * 0.10;
    p->z = wz + (nextRand() - 0.5) * 0.10;
    const double spd = 3.2 + 7.2 * nextRand();
    const double ang = nextRand() * 2.0 * kPiS;
    p->vx = (kind_mode == 2 ? +1.0 : -0.4) * spd;
    p->vy = std::sin(ang) * spd * 0.78 + (kind_mode == 1 ? 2.5 : 0.4);
    p->vz = std::cos(ang) * spd * 0.78;
    p->rx = nextRand() * 6.28; p->ry = nextRand() * 6.28; p->rz = nextRand() * 6.28;
    p->scale = 0.024 + 0.036 * nextRand();
    p->max_age_s = 1.6;
    p->kind = 1;
    // White ceramic powder/shards for Chobham, glowing steel/copper for ERA & RHA
    p->color_hex = (cfg_.armor_array == ShapedArmorArrayKind::ChobhamCeramic && kind_mode == 1)
                       ? 0xe2e8f0u
                       : 0xb45309u;
    p->active = true;
  }
  for (int i = 0; i < n_smoke; ++i) {
    auto* p = alloc();
    if (!p) break;
    *p = ShapedDebris3D{};
    p->x = wx + (nextRand() - 0.5) * 0.18;
    p->y = wy + (nextRand() - 0.5) * 0.18;
    p->z = wz + (nextRand() - 0.5) * 0.18;
    p->vx = (nextRand() - 0.5) * 1.8 + (kind_mode == 2 ? 1.5 : -0.8);
    p->vy = 0.6 + 1.4 * nextRand();
    p->vz = (nextRand() - 0.5) * 1.8;
    p->scale = 0.22 + 0.28 * nextRand();
    p->max_age_s = 1.8;
    p->kind = 2;
    p->color_hex = 0x475569u;
    p->active = true;
  }
}

ShapedChargeSummary ShapedChargeEra3DSolver::step(double dt_real_s) {
  const double dt = std::clamp(dt_real_s, 0.0, 0.030);
  if (!launched_ || dt <= 0.0) return summary_;

  // Ultra-high-speed slow-motion timeline: 1 real second = 110 microseconds (380 us total ~ 3.45 s)!
  const double dt_us = dt * 110.0;
  time_us_ = std::min(kMaxSimUs, time_us_ + dt_us);
  summary_.sim_time_us = time_us_;
  summary_.progress_01 = std::clamp(time_us_ / kMaxSimUs, 0.0, 1.0);
  summary_.cutaway_section = cfg_.cutaway_section;
  summary_.era_flash_01 *= std::exp(-18.0 * dt);

  const double base_x = summary_.warhead_base_x;
  const double ch_len = visChargeLengthM();
  const double ch_rad = visChargeRadiusM();
  const double rear_x = base_x - ch_len;
  const double armor_front = summary_.armor_front_x;
  const double armor_thick = summary_.armor_vis_thick_m;
  const double ob_rad = cfg_.obliquity_deg * kDegToRadS;
  const double armor_los_vis = armor_thick / std::max(0.45, std::cos(ob_rad));
  const double armor_rear_x = armor_front + armor_los_vis;
  const double era_x = summary_.era_center_x;

  // Tandem ATGM timeline: precursor fires at t=0 us (triggers ERA at ~32 us), main 152mm charge detonates at t=95 us!
  const double main_t0_us = eval_.is_tandem ? 95.0 : 0.0;
  const double t_main_us = std::max(0.0, time_us_ - main_t0_us);

  // 1. Precursor charge burst for Tandem ATGM!
  if (eval_.is_tandem && !precursor_fired_ && time_us_ >= 4.0) {
    precursor_fired_ = true;
    const double pre_x = base_x + 0.12;
    for (int i = 0; i < 6; ++i) {
      JetSegment3D seg{};
      seg.x = pre_x - 0.025 * i;
      seg.y = kAxisY;
      seg.z = 0.0;
      seg.vel_ms = 6800.0 - 480.0 * i;
      seg.vx = seg.vel_ms * 1.80e-6;  // True microsecond scale (~0.012 m/us -> hits ERA at ~20 us!)
      seg.length_m = 0.044;
      seg.radius_m = 0.0095;
      seg.temp_k = 1280.0;
      seg.active = true;
      seg.is_precursor = true;
      segments_.push_back(seg);
    }
    spawnBurst(pre_x, kAxisY, 0.0, 0, 32, 8, 8);
  }

  // 2. Main Warhead CJ Detonation Wave sweeping rear_x -> base_x (duration ~42 us)!
  const double det_dur_us = 42.0;
  const double det_frac = std::clamp(t_main_us / det_dur_us, 0.0, 1.0);
  summary_.det_active = (t_main_us > 0.0 && t_main_us < det_dur_us + 18.0);
  summary_.det_front_x = rear_x + ch_len * det_frac;

  // 3. Emit main jet segments (32 for HEAT, 1 monolithic coherent penetrator for EFP!) as liner collapses
  if (!main_fired_ && t_main_us >= (eval_.is_efp_regime ? 36.0 : 16.0)) {
    main_fired_ = true;
    summary_.slug_active = !eval_.is_efp_regime;
    summary_.slug_x = base_x - 0.08;
    if (eval_.is_efp_regime) {
      JetSegment3D efp{};
      efp.x = base_x + 0.14;
      efp.y = kAxisY;
      efp.z = 0.0;
      efp.vel_ms = eval_.jet_tip_vel_ms;
      efp.vx = efp.vel_ms * 3.10e-6;  // Coherent EFP slug cruising ~0.0070 m/us across spaced screen into RHA!
      efp.length_m = ch_rad * 2.25;
      efp.radius_m = ch_rad * 0.44;
      efp.temp_k = 1120.0;
      efp.active = true;
      efp.is_efp_body = true;
      segments_.push_back(efp);
      spawnBurst(base_x, kAxisY, 0.0, 0, 45, 10, 12);
    } else {
      constexpr int kNSeg = 32;
      for (int i = 0; i < kNSeg; ++i) {
        const double frac = static_cast<double>(i) / static_cast<double>(kNSeg - 1);
        JetSegment3D seg{};
        // Linear Birkhoff-PER velocity gradient from tip (8.2-9.5 km/s) to tail (2.2 km/s)!
        seg.vel_ms = eval_.jet_tip_vel_ms * (1.0 - frac) + eval_.jet_tail_vel_ms * frac;
        seg.x = base_x - 0.22 * frac;
        seg.y = kAxisY;
        seg.z = 0.0;
        seg.vx = seg.vel_ms * 1.55e-6;  // True microsecond scale (~0.0128 m/us tip -> ~0.0034 m/us tail!)
        seg.length_m = 0.036 + 0.022 * (1.0 - frac);
        seg.radius_m = std::clamp(ch_rad * (0.115 + 0.075 * frac), 0.0095, 0.023);
        seg.temp_k = 1400.0 - 340.0 * frac;
        seg.active = true;
        segments_.push_back(seg);
      }
      spawnBurst(base_x, kAxisY, 0.0, 0, 58, 12, 14);
    }
  }

  // Advance massive copper slug slowly trailing behind the hypervelocity jet!
  if (summary_.slug_active) {
    summary_.slug_x = std::min(armor_front - 0.14, summary_.slug_x + eval_.slug_vel_ms * 1.35e-6 * dt_us);
  }

  // 4. Advance ERA flyer plates / NERA bulge / Ceramic damage once triggered!
  if (summary_.era_triggered) {
    const double t_era = std::max(0.0, time_us_ - summary_.era_trigger_us);
    if (cfg_.armor_array == ShapedArmorArrayKind::EraKontakt5) {
      // Oblique 55-deg Kontakt-5 steel plates fly outward along plate normal (~1200 m/s)!
      // Front 15mm flyer shoots upward-left (-cos, +sin) directly across the incoming jet axis!
      const double f_disp = std::min(0.68, t_era * 0.0052);
      const double r_disp = std::min(0.45, t_era * 0.0034);
      summary_.era_front_plate_dx = -f_disp * 0.56;
      summary_.era_front_plate_dy = +f_disp * 0.83;
      summary_.era_rear_plate_dx = +r_disp * 0.56;
      summary_.era_rear_plate_dy = -r_disp * 0.83;
    } else if (cfg_.armor_array == ShapedArmorArrayKind::NeraBulging) {
      summary_.nera_bulge_01 = std::clamp(t_era / 38.0, 0.0, 1.0);
    } else if (cfg_.armor_array == ShapedArmorArrayKind::ChobhamCeramic) {
      summary_.ceramic_damage_01 = std::clamp(t_era / 28.0, 0.0, 1.0);
    }
  }

  // 5. Advance every jet segment, check Allison-Vitali breakup, ERA slicing, and Tate-Alekseevskii cavity erosion!
  const bool particulated_now = (!eval_.is_efp_regime) && (t_main_us > eval_.breakup_time_us * 0.72);
  summary_.jet_particulated = particulated_now;

  // Target visual penetration depth in main armor
  const double max_pen_frac = std::clamp(eval_.effective_pen_mm / std::max(40.0, eval_.main_armor_los_mm), 0.05, 1.35);
  const double current_cavity_tip_x =
      armor_front + std::min(1.0, summary_.current_pen_mm / std::max(40.0, eval_.main_armor_los_mm)) * armor_los_vis;

  int n_active = 0;
  int n_disrupted = 0;
  for (std::size_t si = 0; si < segments_.size(); ++si) {
    auto& seg = segments_[si];
    if (!seg.active) {
      if (seg.disrupted) ++n_disrupted;
      continue;
    }

    // Slight radial drift after Allison-Vitali breakup (visible jet particulation!)
    if (particulated_now && !seg.is_efp_body && !seg.is_precursor && !seg.disrupted) {
      const double sign_y = (si % 2 == 0) ? 1.0 : -1.0;
      const double drift = (cfg_.armor_array == ShapedArmorArrayKind::SpacedWhipple ? 0.00018 : 0.00007);
      seg.vy += sign_y * drift * dt_us;
      seg.pitch_rad = std::atan2(seg.vy, std::max(0.0005, seg.vx));
      // Segment stretches & necks thinner as jet breaks up
      seg.radius_m = std::max(0.0060, seg.radius_m * (1.0 - 0.0012 * dt_us));
    }

    const double prev_x = seg.x;
    seg.x += seg.vx * dt_us;
    seg.y += seg.vy * dt_us;
    seg.z += seg.vz * dt_us;

    // Continuous swept intersection against Front Armor Array (ERA / Chobham / NERA / Spaced) at x = era_x!
    if (cfg_.armor_array != ShapedArmorArrayKind::MonolithicRha && !seg.disrupted &&
        seg.x >= era_x - 0.04 && prev_x <= era_x + 0.14) {
      if (!summary_.era_triggered) {
        summary_.era_triggered = true;
        summary_.era_trigger_us = time_us_;
        summary_.era_flash_01 = (cfg_.armor_array == ShapedArmorArrayKind::EraKontakt5) ? 1.5 : 0.7;
        spawnBurst(era_x, kAxisY, 0.0, 1, 78, 28, 16);
      }
      if (seg.is_precursor) {
        // Precursor jet expends itself detonating the ERA cassette!
        seg.active = false;
        seg.consumed = true;
        continue;
      }
      const double t_since_era = std::max(0.0, time_us_ - summary_.era_trigger_us);
      if (cfg_.armor_array == ShapedArmorArrayKind::EraKontakt5) {
        // Active flyer-plate slicing window: 6..88 us after ERA detonation!
        // In Tandem ATGM, main 152mm jet arrives at t_since_era > 105 us when flyer plates have already flown clear!
        const bool flyer_in_path = (t_since_era >= 5.0 && t_since_era <= 88.0);
        if (flyer_in_path && !seg.is_efp_body && (si % 3 != 0 || si > 4)) {
          seg.disrupted = true;
          seg.vy = (si % 2 == 0 ? 1.0 : -0.65) * (0.0038 + 0.0022 * nextRand());
          seg.vz = (nextRand() - 0.5) * 0.0028;
          seg.vx *= 0.44;
          seg.pitch_rad = std::atan2(seg.vy, std::max(0.0005, seg.vx));
          seg.yaw_rad = (nextRand() - 0.5) * 1.4;
          if (si % 4 == 0) spawnBurst(era_x + 0.02, kAxisY, 0.0, 1, 14, 4, 2);
        }
      } else if (cfg_.armor_array == ShapedArmorArrayKind::NeraBulging) {
        if (summary_.nera_bulge_01 > 0.20 && !seg.is_efp_body && (si > 8 && si % 2 == 0)) {
          seg.disrupted = true;
          seg.vy = (si % 4 == 0 ? 0.0022 : -0.0018);
          seg.vx *= 0.65;
          seg.pitch_rad = std::atan2(seg.vy, std::max(0.0005, seg.vx));
        }
      } else if (cfg_.armor_array == ShapedArmorArrayKind::ChobhamCeramic) {
        if (!seg.is_efp_body && (si > 12 && si % 2 == 1)) {
          seg.disrupted = true;
          seg.vx *= 0.48;
          seg.vy = (nextRand() - 0.5) * 0.0022;
          seg.pitch_rad = std::atan2(seg.vy, std::max(0.0005, seg.vx));
        }
      }
    }

    if (seg.disrupted) {
      ++n_disrupted;
      seg.pitch_rad += 0.04 * dt_us;
      if (seg.x > 2.6 || std::abs(seg.y - kAxisY) > 1.4) {
        seg.active = false;
        continue;
      }
      ++n_active;
      continue;
    }

    // Hydrodynamic penetration into Main RHA Plate (x >= armor_front)!
    if (seg.x >= current_cavity_tip_x && !seg.consumed) {
      const double pen_cap_mm = eval_.effective_pen_mm;
      const double stop_mm = eval_.main_armor_perforated ? eval_.main_armor_los_mm : pen_cap_mm;
      if (!summary_.main_perforated && summary_.current_pen_mm < stop_mm) {
        // Tate-Alekseevskii cavity deepening per eroding segment
        const double seg_div = (cfg_.armor_array == ShapedArmorArrayKind::EraKontakt5 && !eval_.is_tandem) ? 9.0 : 15.0;
        const double gain_mm = seg.is_efp_body
                                   ? std::min(stop_mm - summary_.current_pen_mm, dt_us * 4.2)
                                   : std::min(stop_mm - summary_.current_pen_mm, stop_mm / seg_div);
        summary_.current_pen_mm = std::min(stop_mm, summary_.current_pen_mm + gain_mm);
        if (eval_.main_armor_perforated && summary_.current_pen_mm >= eval_.main_armor_los_mm * 0.98) {
          summary_.main_perforated = true;
          summary_.current_pen_mm = eval_.effective_pen_mm;
          if (!behind_burst_fired_) {
            behind_burst_fired_ = true;
            spawnBurst(armor_rear_x + 0.05, kAxisY, 0.0, 2, 110, 34, 20);
          }
        }
        if (!seg.is_efp_body) {
          seg.consumed = true;
          seg.active = false;
          if (si % 3 == 0) spawnBurst(armor_front - 0.02, kAxisY, 0.0, 0, 12, 3, 2);
          continue;
        } else {
          seg.vx *= std::exp(-0.008 * dt_us);
          if (!eval_.main_armor_perforated && summary_.current_pen_mm >= stop_mm * 0.96) {
            seg.vx = 0.0;
          }
        }
      }
      // Once main armor is perforated, residual jet segments shoot out the rear with behind-armor spall cone!
      if (summary_.main_perforated) {
        if (seg.x > armor_rear_x + 2.2) {
          seg.active = false;
          continue;
        }
      } else if (seg.x >= armor_front + std::min(0.95, max_pen_frac) * armor_los_vis) {
        if (!seg.is_efp_body) {
          seg.active = false;
          seg.consumed = true;
          continue;
        }
      }
    }
    ++n_active;
  }
  summary_.active_segments = n_active;
  summary_.segments_disrupted = n_disrupted;

  // 6. Step debris sparks/chunks/smoke
  int n_pts = 0;
  for (auto& p : particles_) {
    if (!p.active) continue;
    p.age_s += dt;
    if (p.age_s >= p.max_age_s) {
      p.active = false;
      continue;
    }
    if (p.kind == 2) {
      const double damp = std::exp(-1.6 * dt);
      p.vx *= damp; p.vz *= damp;
      p.vy = p.vy * damp + 0.65 * dt;
      p.scale = std::min(1.4, p.scale + 0.35 * dt);
    } else {
      const double damp = (p.kind == 1) ? std::exp(-0.4 * dt) : std::exp(-1.4 * dt);
      p.vx *= damp;
      p.vy = p.vy * damp - 4.2 * dt;
      p.vz *= damp;
      p.rx += 6.5 * dt; p.ry += 5.2 * dt; p.rz += 7.0 * dt;
    }
    p.x += p.vx * dt;
    p.y += p.vy * dt;
    p.z += p.vz * dt;
    if (p.y < 0.05) {
      p.y = 0.05;
      p.vy = std::abs(p.vy) * 0.3;
      p.vx *= 0.65; p.vz *= 0.65;
    }
    ++n_pts;
  }
  summary_.active_particles = n_pts;

  // 7. Live phase & outcome banner
  if (summary_.main_perforated) {
    summary_.phase_label = "BEHIND-ARMOR JET & SPALL";
    summary_.outcome = eval_.is_efp_regime
                           ? "EFP PERFORATED MAIN ARMOR! WIDE PLUG & SPALL CONE"
                           : (eval_.is_tandem ? "TANDEM ATGM DEFEATED ERA & PERFORATED MAIN RHA!"
                                              : "SHAPED CHARGE PERFORATED MAIN RHA! COPPER JET EXIT");
  } else if (summary_.current_pen_mm > 5.0 && time_us_ > 240.0) {
    summary_.phase_label = "JET ARRESTED IN ARMOR";
    summary_.outcome = (cfg_.armor_array == ShapedArmorArrayKind::EraKontakt5)
                           ? "ERA KONTAKT-5 SLICED JET! MAIN RHA SURVIVED"
                           : (cfg_.armor_array == ShapedArmorArrayKind::ChobhamCeramic
                                  ? "CHOBHAM CERAMIC COMMINUTED JET! ARMOR HELD"
                                  : (cfg_.armor_array == ShapedArmorArrayKind::NeraBulging
                                         ? "NERA BULGING PLATES DISRUPTED JET! ARMOR HELD"
                                         : "JET PARTICULATED / ARRESTED INSIDE MAIN RHA"));
  } else if (summary_.era_triggered && summary_.current_pen_mm < 5.0) {
    summary_.phase_label = (cfg_.armor_array == ShapedArmorArrayKind::EraKontakt5)
                               ? "ERA FLYER SLICING JET!"
                               : "COMPOSITE ARRAY INTERACTION";
    summary_.outcome = summary_.phase_label;
  } else if (main_fired_) {
    summary_.phase_label = eval_.is_efp_regime ? "EFP LINER INVERSION & FLIGHT" : "BIRKHOFF-PER JET STRETCHING";
    summary_.outcome = summary_.phase_label;
  } else if (precursor_fired_) {
    summary_.phase_label = "TANDEM PRECURSOR CLEARING ERA";
    summary_.outcome = summary_.phase_label;
  } else {
    summary_.phase_label = "CJ DETONATION WAVE SWEEP";
    summary_.outcome = summary_.phase_label;
  }
  return summary_;
}

std::vector<StandoffCurvePoint> ShapedChargeEra3DSolver::computeStandoffCurve() const {
  std::vector<StandoffCurvePoint> pts;
  pts.reserve(16u);
  for (int i = 0; i < 16; ++i) {
    const double so = 0.5 + (7.5 * static_cast<double>(i) / 15.0);
    ShapedChargeConfig c_heat = cfg_;
    c_heat.preset = (cfg_.preset == ShapedChargePreset::HeatTandemAtgm) ? ShapedChargePreset::HeatTandemAtgm
                                                                        : ShapedChargePreset::HeatPg7v;
    c_heat.cone_angle_deg = std::min(cfg_.cone_angle_deg, 55.0);
    c_heat.standoff_calibers = so;
    c_heat.armor_array = ShapedArmorArrayKind::MonolithicRha;
    const auto ev_rha = evaluatePoint(c_heat);

    c_heat.armor_array = ShapedArmorArrayKind::EraKontakt5;
    const auto ev_era = evaluatePoint(c_heat);

    ShapedChargeConfig c_efp = cfg_;
    c_efp.preset = ShapedChargePreset::EfpTantalum;
    c_efp.cone_angle_deg = 134.0;
    c_efp.standoff_calibers = so;
    c_efp.armor_array = ShapedArmorArrayKind::MonolithicRha;
    const auto ev_efp = evaluatePoint(c_efp);

    pts.push_back({so, ev_rha.effective_pen_mm, ev_era.effective_pen_mm, ev_efp.effective_pen_mm});
  }
  return pts;
}

ShapedMeshData ShapedChargeEra3DSolver::buildWarheadAndLinerMesh() const {
  // Builds a watertight 3D Warhead Casing + Octol Explosive Fill + Live Collapsing Copper/Tantalum Liner!
  // In cutaway_section mode (z <= 0), slices cleanly along z = 0 with solid machined cut walls so the viewer
  // sees the sweeping CJ detonation wave, liner collapse angle beta, jet stagnation & EFP dish inversion!
  ShapedMeshData out{};
  const bool cut = cfg_.cutaway_section;
  const int n_th = cut ? 16 : 32;
  const double phi0 = cut ? kPiS : 0.0;
  const double phi_span = cut ? kPiS : (2.0 * kPiS);

  const double base_x = summary_.warhead_base_x;
  const double r_ch = visChargeRadiusM();
  const double len_ch = visChargeLengthM();
  const double rear_x = base_x - len_ch;
  const double det_x = summary_.det_front_x;

  // Helper to emit a solid revolved shell with inner/outer radii and optional z=0 cutaway end-caps
  auto addRevolvedSolid = [&](const std::vector<double>& xs,
                              const std::vector<double>& r_in_v,
                              const std::vector<double>& r_out_v,
                              auto evalColor) {
    const int n_ax = static_cast<int>(xs.size()) - 1;
    const std::uint32_t st = static_cast<std::uint32_t>(n_th + 1);
    auto emitSkin = [&](bool outer) {
      const std::uint32_t b = static_cast<std::uint32_t>(out.positions.size() / 3u);
      for (int ia = 0; ia <= n_ax; ++ia) {
        const double x = xs[static_cast<std::size_t>(ia)];
        const double rad = outer ? r_out_v[static_cast<std::size_t>(ia)] : r_in_v[static_cast<std::size_t>(ia)];
        float cr = 0.5f, cg = 0.5f, cb = 0.5f;
        evalColor(ia, x, outer, cr, cg, cb);
        for (int it = 0; it <= n_th; ++it) {
          const double phi = phi0 + phi_span * (static_cast<double>(it) / static_cast<double>(n_th));
          const double y = kAxisY + rad * std::cos(phi);
          double z = rad * std::sin(phi);
          if (cut && std::abs(z) < 1e-4) z = 0.0;
          out.positions.push_back(static_cast<float>(x));
          out.positions.push_back(static_cast<float>(y));
          out.positions.push_back(static_cast<float>(z));
          out.normals.push_back(0.0f); out.normals.push_back(1.0f); out.normals.push_back(0.0f);
          out.uvs.push_back(static_cast<float>(ia) / static_cast<float>(std::max(1, n_ax)));
          out.uvs.push_back(static_cast<float>(it) / static_cast<float>(n_th));
          out.colors.push_back(cr); out.colors.push_back(cg); out.colors.push_back(cb);
        }
      }
      for (int ia = 0; ia < n_ax; ++ia) {
        for (int it = 0; it < n_th; ++it) {
          const std::uint32_t a = b + static_cast<std::uint32_t>(ia) * st + static_cast<std::uint32_t>(it);
          const std::uint32_t c = a + st;
          if (outer) {
            out.indices.push_back(a); out.indices.push_back(a + 1u); out.indices.push_back(c + 1u);
            out.indices.push_back(a); out.indices.push_back(c + 1u); out.indices.push_back(c);
          } else {
            out.indices.push_back(a); out.indices.push_back(c + 1u); out.indices.push_back(a + 1u);
            out.indices.push_back(a); out.indices.push_back(c); out.indices.push_back(c + 1u);
          }
        }
      }
    };
    emitSkin(true);
    emitSkin(false);

    // Cutaway z=0 flat section faces (bottom ray phi=pi, top ray phi=2*pi) facing +Z!
    if (cut) {
      for (int ray = 0; ray < 2; ++ray) {
        const double sgn = (ray == 0) ? -1.0 : +1.0;
        const std::uint32_t cb0 = static_cast<std::uint32_t>(out.positions.size() / 3u);
        for (int ia = 0; ia <= n_ax; ++ia) {
          const double x = xs[static_cast<std::size_t>(ia)];
          const double r0 = r_in_v[static_cast<std::size_t>(ia)];
          const double r1 = r_out_v[static_cast<std::size_t>(ia)];
          float cr = 0.5f, cg = 0.5f, cb = 0.5f;
          evalColor(ia, x, true, cr, cg, cb);
          for (double rv : {r0, r1}) {
            out.positions.push_back(static_cast<float>(x));
            out.positions.push_back(static_cast<float>(kAxisY + sgn * rv));
            out.positions.push_back(0.0f);
            out.normals.push_back(0.0f); out.normals.push_back(0.0f); out.normals.push_back(1.0f);
            out.uvs.push_back(static_cast<float>(ia) / static_cast<float>(std::max(1, n_ax)));
            out.uvs.push_back(rv == r0 ? 0.0f : 0.25f);
            out.colors.push_back(cr * 1.08f); out.colors.push_back(cg * 1.08f); out.colors.push_back(cb * 1.08f);
          }
        }
        for (int ia = 0; ia < n_ax; ++ia) {
          const std::uint32_t a = cb0 + static_cast<std::uint32_t>(ia * 2);
          if (ray == 1) {
            out.indices.push_back(a); out.indices.push_back(a + 2u); out.indices.push_back(a + 3u);
            out.indices.push_back(a); out.indices.push_back(a + 3u); out.indices.push_back(a + 1u);
          } else {
            out.indices.push_back(a); out.indices.push_back(a + 3u); out.indices.push_back(a + 2u);
            out.indices.push_back(a); out.indices.push_back(a + 1u); out.indices.push_back(a + 3u);
          }
        }
      }
    }
  };

  // 1. Live Collapsing Metallic Liner (Copper for HEAT, Satin Tantalum-Copper for EFP!)
  const double half_ang = 0.5 * cfg_.cone_angle_deg * kDegToRadS;
  const double liner_depth = eval_.is_efp_regime
                                 ? (r_ch * 0.42)
                                 : std::clamp(r_ch / std::max(0.28, std::tan(half_ang)), r_ch * 0.55, len_ch * 0.72);
  const double liner_apex_x = base_x - liner_depth;
  const double wall_t = std::clamp(r_ch * 0.11, 0.009, 0.018);

  constexpr int kNL = 22;
  std::vector<double> lx(kNL + 1), lr_in(kNL + 1), lr_out(kNL + 1);
  const double t_main_us = std::max(0.0, time_us_ - (eval_.is_tandem ? 95.0 : 0.0));
  for (int i = 0; i <= kNL; ++i) {
    const double u = static_cast<double>(i) / static_cast<double>(kNL);  // 0 = apex, 1 = base rim
    double x0 = 0.0, r0 = 0.0;
    if (eval_.is_efp_regime) {
      // Shallow spherical dish profile for EFP
      r0 = 0.004 + (r_ch * 0.88 - 0.004) * u;
      x0 = liner_apex_x + liner_depth * (u * u);
    } else {
      // Sharp conical liner profile for HEAT
      r0 = 0.004 + (r_ch * 0.88 - 0.004) * u;
      x0 = liner_apex_x + liner_depth * u;
    }

    // Live collapse kinematics after CJ detonation front passes x0!
    const double passed = (launched_ && t_main_us > 0.0 && det_x > x0)
                              ? std::clamp((det_x - x0) / std::max(0.08, liner_depth * 0.95) +
                                               std::max(0.0, (t_main_us - 42.0) / 55.0),
                                           0.0, 1.0)
                              : 0.0;
    double x_cur = x0;
    double r_cur = r0;
    if (eval_.is_efp_regime) {
      // EFP dish INVERTS inside-out: center accelerates ahead of rim into flared slug!
      const double inv = passed * passed;
      x_cur = x0 + inv * (0.34 * (1.0 - 0.65 * u * u));
      r_cur = std::max(0.005, r0 * (1.0 - 0.56 * inv * (1.0 - 0.25 * u)));
    } else {
      // HEAT cone collapses radially onto centerline axis (Birkhoff-PER)!
      r_cur = std::max(0.004, r0 * (1.0 - 0.84 * passed));
      x_cur = x0 + passed * (0.18 * (1.0 - 0.55 * u));
    }
    lx[static_cast<std::size_t>(i)] = x_cur;
    lr_in[static_cast<std::size_t>(i)] = std::max(0.003, r_cur - wall_t * (1.0 - 0.25 * passed));
    lr_out[static_cast<std::size_t>(i)] = r_cur + 0.003;
  }

    // 1. Live Collapsing Metallic Liner (hide EFP dish once coherent EFP slug has launched cleanly clear!)
    const bool show_liner = !(eval_.is_efp_regime && main_fired_);
    if (show_liner) {
      addRevolvedSolid(lx, lr_in, lr_out, [&](int /*ia*/, double x, bool /*outer*/, float& cr, float& cg, float& cb) {
        const float hot = (launched_ && det_x > x) ? std::clamp(static_cast<float>((det_x - x) * 4.5), 0.0f, 1.0f) : 0.0f;
        if (eval_.is_efp_regime) {
          cr = 0.62f * (1.0f - hot) + 0.98f * hot;
          cg = 0.56f * (1.0f - hot) + 0.52f * hot;
          cb = 0.50f * (1.0f - hot) + 0.14f * hot;
        } else {
          cr = 0.82f * (1.0f - hot) + 1.00f * hot;
          cg = 0.44f * (1.0f - hot) + 0.68f * hot;
          cb = 0.22f * (1.0f - hot) + 0.18f * hot;
        }
      });
    }

  // 2. High-Explosive Octol / Comp B Fill (sand-gold unburned HE -> cyan-white CJ shock front -> glowing products!)
  constexpr int kNHe = 18;
  std::vector<double> hx(kNHe + 1), hr_in(kNHe + 1), hr_out(kNHe + 1);
  for (int i = 0; i <= kNHe; ++i) {
    const double u = static_cast<double>(i) / static_cast<double>(kNHe);
    const double x = rear_x + len_ch * u;
    hx[static_cast<std::size_t>(i)] = x;
    double r_cavity = 0.004;
    if (x >= liner_apex_x) {
      const double lu = std::clamp((x - liner_apex_x) / std::max(0.02, liner_depth), 0.0, 1.0);
      r_cavity = eval_.is_efp_regime ? (r_ch * 0.88 * std::sqrt(lu)) : (r_ch * 0.88 * lu);
    }
    // Slight gas expansion after CJ wave passes
    const double exp_k = (launched_ && det_x > x) ? (1.0 + 0.16 * std::clamp((det_x - x) * 2.5, 0.0, 1.0)) : 1.0;
    hr_in[static_cast<std::size_t>(i)] = std::min(r_ch * 0.89, r_cavity);
    hr_out[static_cast<std::size_t>(i)] = r_ch * 0.91 * exp_k;
  }
  addRevolvedSolid(hx, hr_in, hr_out, [&](int /*ia*/, double x, bool /*outer*/, float& cr, float& cg, float& cb) {
    if (!launched_ || t_main_us <= 0.0) {
      // Unburned Octol / Comp B explosive charge (warm military ochre-tan)
      cr = 0.68f; cg = 0.56f; cb = 0.28f;
    } else if (std::abs(x - det_x) < 0.038 && summary_.det_active) {
      // Blazing CJ detonation shock front (bright cyan-white plasma line!)
      cr = 0.72f; cg = 0.95f; cb = 1.00f;
    } else if (x < det_x) {
      // Expanding post-detonation hot gas products (cooling deep orange-amber -> smoky charcoal)
      const float age = std::clamp(static_cast<float>((det_x - x) / std::max(0.15, len_ch)), 0.0f, 1.0f);
      cr = 0.94f * (1.0f - age) + 0.18f * age;
      cg = 0.44f * (1.0f - age) + 0.14f * age;
      cb = 0.10f * (1.0f - age) + 0.12f * age;
    } else {
      cr = 0.68f; cg = 0.56f; cb = 0.28f;
    }
  });

  // 3. Dark Olive Steel Warhead Outer Casing (expands & fragments slightly behind CJ wave!)
  constexpr int kNC = 12;
  std::vector<double> cx(kNC + 1), cr_in(kNC + 1), cr_out(kNC + 1);
  for (int i = 0; i <= kNC; ++i) {
    const double u = static_cast<double>(i) / static_cast<double>(kNC);
    const double x = rear_x - 0.02 + (len_ch + 0.04) * u;
    const double exp_k = (launched_ && det_x > x) ? (1.0 + 0.20 * std::clamp((det_x - x) * 2.5, 0.0, 1.0)) : 1.0;
    cx[static_cast<std::size_t>(i)] = x;
    cr_in[static_cast<std::size_t>(i)] = r_ch * 0.91 * exp_k;
    cr_out[static_cast<std::size_t>(i)] = r_ch * 1.04 * exp_k;
  }
  addRevolvedSolid(cx, cr_in, cr_out, [&](int /*ia*/, double /*x*/, bool /*outer*/, float& cr, float& cg, float& cb) {
    cr = 0.24f; cg = 0.28f; cb = 0.24f;  // Military dark olive ordnance steel casing
  });

  return out;
}

ShapedMeshData ShapedChargeEra3DSolver::buildMainArmorMesh() const {
  // High-res 48x20 Polar-to-Square Solid Sloped Main RHA Armor Block with:
  //   - Exact horizontal world-ray coaxial alignment (Delta world_y == 0.0 mm at EVERY obliquity!)
  //   - Live deepening Tate-Alekseevskii hydrodynamic cavity with glowing copper jet lining!
  //   - Forged upturned front coronet lip + 6 separate curled 3D exit petals when perforated!
  //   - Clean solid z = 0 metallurgical cutaway revealing cavity profile & wall thickness!
  ShapedMeshData out{};
  constexpr int kNThetaFull = 48;
  constexpr int kNRad = 20;
  const bool cut = cfg_.cutaway_section;
  const int n_th = cut ? (kNThetaFull / 2) : kNThetaFull;
  const double phi0 = cut ? kPiS : 0.0;
  const double phi_span = cut ? kPiS : (2.0 * kPiS);

  const double half_w = 0.5 * kArmorWidthM;
  const double half_h = 0.5 * kArmorHeightM;
  const double t_vis = summary_.armor_vis_thick_m;
  const double half_t = 0.5 * t_vis;
  const double th = cfg_.obliquity_deg * kDegToRadS;
  const double ct = std::cos(th);
  const double st = std::sin(th);
  const double up_x = -st;
  const double up_y = +ct;

  // World-space center of sloped armor block is at (armor_front_x + 0.5 * armor_los_vis, kAxisY, 0)
  // Exact entry & exit local Y on front (-half_t) and rear (+half_t) faces:
  const double y_off = std::clamp(half_t * std::tan(th), 0.0, 0.42);
  const double y_entry = -y_off;
  const double y_exit = +y_off;

  const double pen_frac = std::clamp(summary_.current_pen_mm / std::max(40.0, eval_.main_armor_los_mm), 0.0, 1.0);
  const bool has_cavity = (pen_frac > 0.02);
  const bool perforated = summary_.main_perforated && (pen_frac >= 0.97);

  // HEAT drills a sleek narrow 28-44 mm hydrodynamic channel; EFP punches a wide 85-115 mm crater!
  const double r_cav = eval_.is_efp_regime
                           ? std::clamp(visChargeRadiusM() * 0.72, 0.055, 0.115)
                           : std::clamp(visChargeRadiusM() * 0.34, 0.028, 0.055);
  const double slot_stretch = std::clamp(1.0 / std::max(0.45, ct), 1.0, 2.25);
  const double r_in_front = has_cavity ? (r_cav * std::clamp(pen_frac * 4.0, 0.35, 1.0)) : 0.002;
  // Keep rear ring matched to r_in_front so cutaway z=0 cut-plane frames a clean horizontal corridor;
  // when !perforated, we cap the rear face cleanly with a solid steel center disc!
  const double r_in_rear = perforated ? (r_cav * 0.88) : r_in_front;

  const float base_r = 0.19f, base_g = 0.22f, base_b = 0.20f;  // Dark olive-graphite RHA 300 HB
  auto evalMeta = [&](float soot, float temper, float bare, float copper, float glow,
                      float& cr, float& cg, float& cb) {
    cr = base_r; cg = base_g; cb = base_b;
    const float sw = std::clamp(soot, 0.0f, 0.90f);
    cr = cr * (1.0f - sw) + 0.025f * sw;
    cg = cg * (1.0f - sw) + 0.025f * sw;
    cb = cb * (1.0f - sw) + 0.032f * sw;
    const float tw = std::clamp(temper, 0.0f, 0.85f);
    cr = cr * (1.0f - tw) + 0.24f * tw;
    cg = cg * (1.0f - tw) + 0.22f * tw;
    cb = cb * (1.0f - tw) + 0.54f * tw;
    const float bw = std::clamp(bare, 0.0f, 0.88f);
    cr = cr * (1.0f - bw) + 0.60f * bw;
    cg = cg * (1.0f - bw) + 0.64f * bw;
    cb = cb * (1.0f - bw) + 0.70f * bw;
    // Signature smeared glowing copper jet lining inside HEAT hydrodynamic cavity!
    const float cu = std::clamp(copper, 0.0f, 0.92f);
    cr = cr * (1.0f - cu) + 0.88f * cu;
    cg = cg * (1.0f - cu) + 0.42f * cu;
    cb = cb * (1.0f - cu) + 0.16f * cu;
    const float gw = std::clamp(glow, 0.0f, 0.88f);
    cr = cr * (1.0f - gw) + 0.98f * gw;
    cg = cg * (1.0f - gw) + 0.36f * gw;
    cb = cb * (1.0f - gw) + 0.06f * gw;
  };

  auto polarToYZ = [&](double s, double phi, double y_c, double r_in, double& ly, double& lz) {
    const double cp = std::cos(phi);
    const double sp = std::sin(phi);
    const double r_edge0 = half_w / std::max(0.001, std::max(std::abs(cp), std::abs(sp)));
    const double y_edge = r_edge0 * cp;
    const double z_edge = r_edge0 * sp;
    const double y_in = y_c + (r_in * slot_stretch) * cp;
    const double z_in = r_in * sp;
    const double ws = 0.14 * s + 0.86 * std::pow(s, 2.35);
    ly = std::clamp(y_in * (1.0 - ws) + y_edge * ws, -half_h, +half_h);
    lz = std::clamp(z_in * (1.0 - ws) + z_edge * ws, -half_w, +half_w);
    if (cut && std::abs(lz) < 1e-4) lz = 0.0;
  };

  auto evalFace = [&](bool is_rear, double ly0, double lz, double& out_x, double& out_y,
                      float& cr, float& cg, float& cb) {
    const double y_hit = is_rear ? y_exit : y_entry;
    const double ly_rel = ly0 - y_hit;
    const double phi = std::atan2(lz, ly_rel);
    const double r_ell = std::hypot(ly_rel / slot_stretch, lz);
    const double r_norm = r_ell / std::max(0.020, r_cav);
    double d_ax = 0.0;
    float soot = 0.0f, temper = 0.0f, bare = 0.0f, copper = 0.0f, glow = 0.0f;

    if (has_cavity) {
      const double haz = std::exp(-std::pow((r_norm - 1.65) / 0.42, 2.0));
      const double soot_r = std::exp(-std::pow((r_norm - 2.35) / 0.78, 2.0));
      const double rim = std::exp(-std::pow((r_norm - 1.18) / 0.34, 2.0));
      const double crown = 0.85 + 0.24 * std::cos(6.0 * phi + 0.3);
      if (!is_rear) {
        // High forged coronet entry lip (huge extruded splash for HEAT & EFP!)
        const double p_vis = std::clamp(pen_frac * 2.5, 0.2, 1.0);
        d_ax = p_vis * (-0.068 * rim * crown);
        bare = static_cast<float>(p_vis * 0.72 * rim);
        copper = static_cast<float>(p_vis * (eval_.is_efp_regime ? 0.35 : 0.78) * rim);
        glow = static_cast<float>(p_vis * 0.45 * rim);
        temper = static_cast<float>(p_vis * 0.85 * haz);
        soot = static_cast<float>(p_vis * 0.88 * soot_r);
      } else {
        if (perforated) {
          const double sh = std::exp(-std::pow((r_norm - 1.25) / 0.58, 2.0));
          d_ax = +0.062 * sh * crown;
          bare = static_cast<float>(0.82 * rim);
          copper = static_cast<float>((eval_.is_efp_regime ? 0.25 : 0.65) * rim);
          glow = static_cast<float>(0.65 * rim);
          temper = static_cast<float>(0.85 * haz);
          soot = static_cast<float>(0.68 * soot_r);
        } else if (pen_frac > 0.62) {
          // Incipient rear plastic bulge dome when cavity approaches back face!
          const double b_k = std::clamp((pen_frac - 0.62) / 0.36, 0.0, 1.0);
          const double dome = std::exp(-(r_norm * r_norm) / 4.2);
          d_ax = +0.075 * b_k * dome;
          temper = static_cast<float>(0.78 * b_k * dome);
          glow = static_cast<float>(0.35 * b_k * dome);
        }
      }
    }
    const double edge_taper = std::clamp(1.0 - std::pow(std::max(std::abs(ly0) / half_h, std::abs(lz) / half_w), 6.0), 0.0, 1.0);
    // World-Y invariant displacement strictly along horizontal jet flight axis (+cos th, +sin th)!
    out_x = (is_rear ? +half_t : -half_t) + d_ax * ct;
    out_y = ly0 + d_ax * st * edge_taper;
    evalMeta(soot, temper, bare, copper, glow, cr, cg, cb);
  };

  const std::uint32_t front_base = 0u;
  const std::uint32_t stride_th = static_cast<std::uint32_t>(n_th + 1);
  const std::uint32_t verts_per_face = static_cast<std::uint32_t>((kNRad + 1) * (n_th + 1));
  const std::uint32_t rear_base = verts_per_face;

  auto emitFace = [&](bool is_rear) {
    const std::uint32_t base = static_cast<std::uint32_t>(out.positions.size() / 3u);
    const double y_c = is_rear ? y_exit : y_entry;
    const double r_in = is_rear ? r_in_rear : r_in_front;
    for (int ir = 0; ir <= kNRad; ++ir) {
      const double s = static_cast<double>(ir) / static_cast<double>(kNRad);
      for (int it = 0; it <= n_th; ++it) {
        const double phi = phi0 + phi_span * (static_cast<double>(it) / static_cast<double>(n_th));
        double ly0 = 0.0, lz = 0.0, lx = 0.0, ly = 0.0;
        polarToYZ(s, phi, y_c, r_in, ly0, lz);
        float cr = 0.2f, cg = 0.2f, cb = 0.2f;
        evalFace(is_rear, ly0, lz, lx, ly, cr, cg, cb);
        out.positions.push_back(static_cast<float>(lx));
        out.positions.push_back(static_cast<float>(ly));
        out.positions.push_back(static_cast<float>(lz));
        out.normals.push_back(is_rear ? +1.0f : -1.0f); out.normals.push_back(0.0f); out.normals.push_back(0.0f);
        out.uvs.push_back(static_cast<float>((lz + half_w) / kArmorWidthM));
        out.uvs.push_back(static_cast<float>((ly0 + half_h) / kArmorHeightM));
        out.colors.push_back(cr); out.colors.push_back(cg); out.colors.push_back(cb);
      }
    }
    for (int ir = 0; ir < kNRad; ++ir) {
      for (int it = 0; it < n_th; ++it) {
        const std::uint32_t a = base + static_cast<std::uint32_t>(ir) * stride_th + static_cast<std::uint32_t>(it);
        const std::uint32_t c = a + stride_th;
        if (is_rear) {
          out.indices.push_back(a); out.indices.push_back(c); out.indices.push_back(c + 1u);
          out.indices.push_back(a); out.indices.push_back(c + 1u); out.indices.push_back(a + 1u);
        } else {
          out.indices.push_back(a); out.indices.push_back(c + 1u); out.indices.push_back(c);
          out.indices.push_back(a); out.indices.push_back(a + 1u); out.indices.push_back(c + 1u);
        }
      }
    }
  };
  emitFace(false);
  emitFace(true);

  // When not perforated, cap the center disc on the rear face cleanly so the back of the armor is 100% solid!
  if (!perforated && has_cavity) {
    const std::uint32_t cap_c = static_cast<std::uint32_t>(out.positions.size() / 3u);
    double cx = +half_t, cy = y_exit;
    float ccr = 0.2f, ccg = 0.2f, ccb = 0.2f;
    evalFace(true, y_exit, 0.0, cx, cy, ccr, ccg, ccb);
    out.positions.push_back(static_cast<float>(cx));
    out.positions.push_back(static_cast<float>(cy));
    out.positions.push_back(0.0f);
    out.normals.push_back(+1.0f); out.normals.push_back(0.0f); out.normals.push_back(0.0f);
    out.uvs.push_back(0.5f); out.uvs.push_back(0.5f);
    out.colors.push_back(ccr); out.colors.push_back(ccg); out.colors.push_back(ccb);
    for (int it = 0; it < n_th; ++it) {
      const std::uint32_t a = rear_base + static_cast<std::uint32_t>(it);
      out.indices.push_back(cap_c);
      out.indices.push_back(a);
      out.indices.push_back(a + 1u);
    }
  }

  // Outer perimeter thickness wall (ir = kNRad)
  {
    const std::uint32_t eb = static_cast<std::uint32_t>(out.positions.size() / 3u);
    for (int it = 0; it <= n_th; ++it) {
      const std::uint32_t fi = front_base + static_cast<std::uint32_t>(kNRad) * stride_th + static_cast<std::uint32_t>(it);
      const std::uint32_t ri = rear_base + static_cast<std::uint32_t>(kNRad) * stride_th + static_cast<std::uint32_t>(it);
      for (std::uint32_t src : {fi, ri}) {
        out.positions.push_back(out.positions[src * 3u + 0u]);
        out.positions.push_back(out.positions[src * 3u + 1u]);
        out.positions.push_back(out.positions[src * 3u + 2u]);
        out.normals.push_back(0.0f); out.normals.push_back(1.0f); out.normals.push_back(0.0f);
        out.uvs.push_back(static_cast<float>(it) / static_cast<float>(n_th));
        out.uvs.push_back(src == fi ? 0.0f : 0.25f);
        out.colors.push_back(base_r * 1.15f); out.colors.push_back(base_g * 1.15f); out.colors.push_back(base_b * 1.15f);
      }
    }
    for (int it = 0; it < n_th; ++it) {
      const std::uint32_t a = eb + static_cast<std::uint32_t>(it * 2);
      out.indices.push_back(a); out.indices.push_back(a + 2u); out.indices.push_back(a + 3u);
      out.indices.push_back(a); out.indices.push_back(a + 3u); out.indices.push_back(a + 1u);
    }
  }

  // Live Growing Hydrodynamic Cavity / Through-Bore Wall (coaxial with world horizontal jet!)
  constexpr int kNTun = 12;
  std::uint32_t tun_base = 0u;
  if (has_cavity) {
    tun_base = static_cast<std::uint32_t>(out.positions.size() / 3u);
    const double los_vis = t_vis / std::max(0.45, ct);
    const double cav_len_vis = perforated ? los_vis : (los_vis * std::clamp(pen_frac, 0.04, 0.94));
    for (int ia = 0; ia <= kNTun; ++ia) {
      const double u = static_cast<double>(ia) / static_cast<double>(kNTun);
      // Taper slightly toward rounded blind cavity tip unless perforated!
      const double r_scale = perforated
                                 ? (1.0 - 0.12 * std::sin(kPiS * u) - 0.14 * u)
                                 : (u > 0.85 ? std::sqrt(std::max(0.0004, 1.0 - std::pow((u - 0.85) / 0.15, 2.0))) * 0.72
                                             : (1.0 - 0.28 * u));
      for (int it = 0; it <= n_th; ++it) {
        const std::uint32_t fi = front_base + static_cast<std::uint32_t>(it);
        const std::uint32_t ri = rear_base + static_cast<std::uint32_t>(it);
        double px = 0.0, py = 0.0, pz = 0.0;
        if (perforated) {
          const double fx = out.positions[fi * 3u + 0u], fy = out.positions[fi * 3u + 1u], fz = out.positions[fi * 3u + 2u];
          const double rx = out.positions[ri * 3u + 0u], ry = out.positions[ri * 3u + 1u], rz = out.positions[ri * 3u + 2u];
          const double bx = fx + (rx - fx) * u;
          const double by = fy + (ry - fy) * u;
          const double bz = fz + (rz - fz) * u;
          const double hw = bx * up_x + by * up_y;
          const double shrink = (1.0 - (1.0 - 0.11 * std::sin(kPiS * u))) * hw;
          px = bx - shrink * up_x;
          py = by - shrink * up_y;
          pz = bz * (1.0 - 0.11 * std::sin(kPiS * u));
        } else {
          // Blind growing hydrodynamic cavity advancing strictly along world +X = (ct, st, 0)!
          const double fx = out.positions[fi * 3u + 0u], fy = out.positions[fi * 3u + 1u], fz = out.positions[fi * 3u + 2u];
          const double ax_adv = cav_len_vis * u;
          const double bx = fx + ax_adv * ct;
          const double by = fy + ax_adv * st;
          const double hw = bx * up_x + by * up_y;
          const double shrink = (1.0 - r_scale) * hw;
          px = bx - shrink * up_x;
          py = by - shrink * up_y;
          pz = fz * r_scale;
        }
        out.positions.push_back(static_cast<float>(px));
        out.positions.push_back(static_cast<float>(py));
        out.positions.push_back(static_cast<float>(pz));
        out.normals.push_back(0.0f); out.normals.push_back(-1.0f); out.normals.push_back(0.0f);
        out.uvs.push_back(static_cast<float>(it) / static_cast<float>(n_th));
        out.uvs.push_back(static_cast<float>(u));
        float cr = 0.0f, cg = 0.0f, cb = 0.0f;
        const float cu_w = eval_.is_efp_regime ? 0.30f : (0.85f * (0.75f + 0.25f * static_cast<float>(std::sin(u * 30.0))));
        const float tip_glow = static_cast<float>(perforated ? (0.45 + 0.35 * std::sin(kPiS * u)) : (0.35 + 0.65 * u * u));
        evalMeta(0.0f, 0.20f, 0.55f, cu_w, tip_glow, cr, cg, cb);
        out.colors.push_back(cr); out.colors.push_back(cg); out.colors.push_back(cb);
      }
    }
    for (int ia = 0; ia < kNTun; ++ia) {
      for (int it = 0; it < n_th; ++it) {
        const std::uint32_t a = tun_base + static_cast<std::uint32_t>(ia) * stride_th + static_cast<std::uint32_t>(it);
        const std::uint32_t c = a + stride_th;
        out.indices.push_back(a); out.indices.push_back(c); out.indices.push_back(c + 1u);
        out.indices.push_back(a); out.indices.push_back(c + 1u); out.indices.push_back(a + 1u);
      }
    }
  }

  // 6 Coaxial Curled 3D Exit Petals when perforated!
  if (perforated) {
    constexpr int kNPet = 6;
    const double petal_thick = std::clamp(t_vis * 0.14, 0.014, 0.032);
    const double petal_len = std::clamp(r_cav * 1.95, 0.055, 0.18);
    for (int pi = 0; pi < kNPet; ++pi) {
      const double phi_c = (static_cast<double>(pi) + 0.5) * (2.0 * kPiS / static_cast<double>(kNPet));
      if (cut && std::sin(phi_c) > 0.0) continue;
      const double half_ang = (kPiS / static_cast<double>(kNPet)) * 0.74;
      constexpr int kPL = 5, kPW = 3;
      for (int side = 0; side < 2; ++side) {
        const std::uint32_t pb = static_cast<std::uint32_t>(out.positions.size() / 3u);
        for (int il = 0; il <= kPL; ++il) {
          const double v = static_cast<double>(il) / static_cast<double>(kPL);
          const double curl = 1.42 * v * v;
          const double cur_l = petal_len * v;
          const double t_off = (side == 0) ? 0.0 : -petal_thick * (1.0 - 0.4 * v);
          const double ax_d = cur_l * std::cos(curl) + t_off * std::sin(curl);
          const double rad_d = cur_l * std::sin(curl) - t_off * std::cos(curl);
          for (int iw = 0; iw <= kPW; ++iw) {
            const double uw = (static_cast<double>(iw) / static_cast<double>(kPW)) * 2.0 - 1.0;
            const double phi = phi_c + uw * half_ang * (1.0 - 0.35 * v * v);
            const double cp = std::cos(phi), sp = std::sin(phi);
            const double ry_in = y_exit + r_in_rear * slot_stretch * cp;
            const double rz0 = r_in_rear * sp;
            double rx0 = +half_t, ry0 = ry_in;
            float cr = 0.0f, cg = 0.0f, cb = 0.0f;
            evalFace(true, ry_in, rz0, rx0, ry0, cr, cg, cb);
            const double px = rx0 + ax_d * ct + rad_d * (-st * cp);
            const double py = ry0 + ax_d * st + rad_d * (ct * cp);
            double pz = rz0 + rad_d * sp;
            if (cut && pz > -0.001) pz = -0.001;
            out.positions.push_back(static_cast<float>(px));
            out.positions.push_back(static_cast<float>(py));
            out.positions.push_back(static_cast<float>(pz));
            out.normals.push_back(1.0f); out.normals.push_back(0.0f); out.normals.push_back(0.0f);
            out.uvs.push_back(static_cast<float>(iw) / static_cast<float>(kPW));
            out.uvs.push_back(static_cast<float>(v));
            evalMeta(0.0f, 0.30f * static_cast<float>(1.0 - v), 0.78f,
                     eval_.is_efp_regime ? 0.25f : 0.65f * static_cast<float>(1.0 - v),
                     0.62f * static_cast<float>(1.0 - 0.6 * v), cr, cg, cb);
            out.colors.push_back(cr); out.colors.push_back(cg); out.colors.push_back(cb);
          }
        }
        const std::uint32_t pws = static_cast<std::uint32_t>(kPW + 1);
        for (int il = 0; il < kPL; ++il) {
          for (int iw = 0; iw < kPW; ++iw) {
            const std::uint32_t a = pb + static_cast<std::uint32_t>(il) * pws + static_cast<std::uint32_t>(iw);
            const std::uint32_t c = a + pws;
            if (side == 0) {
              out.indices.push_back(a); out.indices.push_back(c); out.indices.push_back(c + 1u);
              out.indices.push_back(a); out.indices.push_back(c + 1u); out.indices.push_back(a + 1u);
            } else {
              out.indices.push_back(a); out.indices.push_back(c + 1u); out.indices.push_back(c);
              out.indices.push_back(a); out.indices.push_back(a + 1u); out.indices.push_back(c + 1u);
            }
          }
        }
      }
    }
  }

  // Solid z = 0 Machined Cross-Section Cut-Plane Wall (revealing exact growing cavity profile & wall thickness!)
  if (cut) {
    for (int ray = 0; ray < 2; ++ray) {
      const std::uint32_t it_col = (ray == 0) ? 0u : static_cast<std::uint32_t>(n_th);
      const std::uint32_t cbase = static_cast<std::uint32_t>(out.positions.size() / 3u);
      for (int ir = 0; ir <= kNRad; ++ir) {
        const std::uint32_t fi = front_base + static_cast<std::uint32_t>(ir) * stride_th + it_col;
        const std::uint32_t ri = rear_base + static_cast<std::uint32_t>(ir) * stride_th + it_col;
        const double s = static_cast<double>(ir) / static_cast<double>(kNRad);
        const float heat = static_cast<float>((has_cavity ? 1.0 : 0.0) * std::exp(-s * 4.8));
        const float haz = static_cast<float>((has_cavity ? 1.0 : 0.0) * std::exp(-std::pow((s - 0.22) / 0.12, 2.0)));
        for (std::uint32_t src : {fi, ri}) {
          out.positions.push_back(out.positions[src * 3u + 0u]);
          out.positions.push_back(out.positions[src * 3u + 1u]);
          out.positions.push_back(0.0f);
          out.normals.push_back(0.0f); out.normals.push_back(0.0f); out.normals.push_back(+1.0f);
          out.uvs.push_back(static_cast<float>(s));
          out.uvs.push_back(src == fi ? 0.0f : 0.25f);
          float cr = 0.0f, cg = 0.0f, cb = 0.0f;
          evalMeta(0.0f, 0.72f * haz, 0.36f, 0.32f * heat, 0.65f * heat, cr, cg, cb);
          out.colors.push_back(cr); out.colors.push_back(cg); out.colors.push_back(cb);
        }
      }
      for (int ir = 0; ir < kNRad; ++ir) {
        const std::uint32_t a = cbase + static_cast<std::uint32_t>(ir * 2);
        if (ray == 0) {
          out.indices.push_back(a); out.indices.push_back(a + 2u); out.indices.push_back(a + 3u);
          out.indices.push_back(a); out.indices.push_back(a + 3u); out.indices.push_back(a + 1u);
        } else {
          out.indices.push_back(a); out.indices.push_back(a + 1u); out.indices.push_back(a + 3u);
          out.indices.push_back(a); out.indices.push_back(a + 3u); out.indices.push_back(a + 2u);
        }
      }
    }
    // When NOT perforated, close the remaining unpenetrated steel steel ligament behind the blind cavity tip!
    if (!perforated) {
      const std::uint32_t lb = static_cast<std::uint32_t>(out.positions.size() / 3u);
      const std::uint32_t r0 = rear_base;
      const std::uint32_t r1 = rear_base + static_cast<std::uint32_t>(n_th);
      const std::uint32_t t0 = has_cavity ? (tun_base + static_cast<std::uint32_t>(kNTun) * stride_th) : front_base;
      const std::uint32_t t1 = has_cavity ? (t0 + static_cast<std::uint32_t>(n_th)) : (front_base + static_cast<std::uint32_t>(n_th));
      // Bridge bottom cavity wall -> tip -> rear and top cavity wall -> tip -> rear cleanly!
      if (has_cavity) {
        // Fill solid steel wedge between blind cavity upper/lower profiles and front-to-rear cut edge
        for (int ray = 0; ray < 2; ++ray) {
          const std::uint32_t it_col = (ray == 0) ? 0u : static_cast<std::uint32_t>(n_th);
          const std::uint32_t ri = rear_base + it_col;
          const float rx = out.positions[ri * 3u + 0u];
          const float ry = out.positions[ri * 3u + 1u];
          const std::uint32_t fb = static_cast<std::uint32_t>(out.positions.size() / 3u);
          // Rear anchor vertex
          out.positions.push_back(rx); out.positions.push_back(ry); out.positions.push_back(0.0f);
          out.normals.push_back(0.0f); out.normals.push_back(0.0f); out.normals.push_back(1.0f);
          out.uvs.push_back(0.5f); out.uvs.push_back(0.25f);
          float cr = 0.0f, cg = 0.0f, cb = 0.0f;
          evalMeta(0.0f, 0.35f, 0.38f, 0.0f, 0.15f, cr, cg, cb);
          out.colors.push_back(cr); out.colors.push_back(cg); out.colors.push_back(cb);
          for (int ia = 0; ia <= kNTun; ++ia) {
            const std::uint32_t ti = tun_base + static_cast<std::uint32_t>(ia) * stride_th + it_col;
            out.positions.push_back(out.positions[ti * 3u + 0u]);
            out.positions.push_back(out.positions[ti * 3u + 1u]);
            out.positions.push_back(0.0f);
            out.normals.push_back(0.0f); out.normals.push_back(0.0f); out.normals.push_back(1.0f);
            out.uvs.push_back(static_cast<float>(ia) / static_cast<float>(kNTun)); out.uvs.push_back(0.1f);
            const float u = static_cast<float>(ia) / static_cast<float>(kNTun);
            evalMeta(0.0f, 0.45f, 0.40f, 0.45f * u, 0.65f * u, cr, cg, cb);
            out.colors.push_back(cr); out.colors.push_back(cg); out.colors.push_back(cb);
          }
          for (int ia = 0; ia < kNTun; ++ia) {
            const std::uint32_t v1 = fb + 1u + static_cast<std::uint32_t>(ia);
            const std::uint32_t v2 = v1 + 1u;
            if (ray == 0) {
              out.indices.push_back(fb); out.indices.push_back(v1); out.indices.push_back(v2);
            } else {
              out.indices.push_back(fb); out.indices.push_back(v2); out.indices.push_back(v1);
            }
          }
        }
      }
      for (std::uint32_t src : {t0, r0, t1, r1}) {
        out.positions.push_back(out.positions[src * 3u + 0u]);
        out.positions.push_back(out.positions[src * 3u + 1u]);
        out.positions.push_back(0.0f);
        out.normals.push_back(0.0f); out.normals.push_back(0.0f); out.normals.push_back(1.0f);
        out.uvs.push_back(0.0f); out.uvs.push_back(0.15f);
        float cr = 0.0f, cg = 0.0f, cb = 0.0f;
        evalMeta(0.0f, 0.35f, 0.38f, has_cavity ? 0.25f : 0.0f, has_cavity ? 0.45f : 0.0f, cr, cg, cb);
        out.colors.push_back(cr); out.colors.push_back(cg); out.colors.push_back(cb);
      }
      const std::uint32_t qb = static_cast<std::uint32_t>(out.positions.size() / 3u) - 4u;
      (void)lb;
      out.indices.push_back(qb + 0u); out.indices.push_back(qb + 1u); out.indices.push_back(qb + 3u);
      out.indices.push_back(qb + 0u); out.indices.push_back(qb + 3u); out.indices.push_back(qb + 2u);
    }
  }

  return out;
}

std::string ShapedChargeEra3DSolver::statusJson() const {
  std::ostringstream os;
  os << std::fixed << std::setprecision(1)
     << "{"
     << "\"sim_time_us\":" << summary_.sim_time_us << ","
     << "\"phase_label\":\"" << summary_.phase_label << "\","
     << "\"regime_code\":\"" << summary_.regime_code << "\","
     << "\"caliber_mm\":" << summary_.caliber_mm << ","
     << "\"cone_angle_deg\":" << summary_.cone_angle_deg << ","
     << "\"standoff_calibers\":" << std::setprecision(2) << summary_.standoff_calibers << ","
     << std::setprecision(1)
     << "\"armor_thickness_mm\":" << summary_.armor_thickness_mm << ","
     << "\"obliquity_deg\":" << summary_.obliquity_deg << ","
     << "\"main_los_mm\":" << summary_.main_los_mm << ","
     << "\"jet_tip_vel_ms\":" << summary_.jet_tip_vel_ms << ","
     << "\"slug_vel_ms\":" << summary_.slug_vel_ms << ","
     << "\"breakup_time_us\":" << summary_.breakup_time_us << ","
     << "\"current_pen_mm\":" << summary_.current_pen_mm << ","
     << "\"max_pen_mm\":" << summary_.max_pen_mm << ","
     << "\"disruption_pct\":" << summary_.disruption_pct << ","
     << "\"residual_vel_ms\":" << summary_.residual_vel_ms << ","
     << "\"segments_disrupted\":" << summary_.segments_disrupted << ","
     << "\"active_segments\":" << summary_.active_segments << ","
     << "\"era_triggered\":" << (summary_.era_triggered ? "true" : "false") << ","
     << "\"main_perforated\":" << (summary_.main_perforated ? "true" : "false") << ","
     << "\"jet_particulated\":" << (summary_.jet_particulated ? "true" : "false") << ","
     << "\"cutaway_section\":" << (summary_.cutaway_section ? "true" : "false") << ","
     << "\"outcome\":\"" << summary_.outcome << "\""
     << "}";
  return os.str();
}

std::string ShapedChargeEra3DSolver::curveJson() const {
  const auto pts = computeStandoffCurve();
  std::ostringstream os;
  os << std::fixed << std::setprecision(1)
     << "{\"cur_so\":" << std::setprecision(2) << cfg_.standoff_calibers
     << ",\"cur_pen\":" << std::setprecision(1) << eval_.effective_pen_mm
     << ",\"los_mm\":" << eval_.main_armor_los_mm
     << ",\"pts\":[";
  for (std::size_t i = 0; i < pts.size(); ++i) {
    if (i > 0) os << ",";
    os << "[" << std::setprecision(2) << pts[i].standoff_d << ","
       << std::setprecision(1) << pts[i].heat_rha_pen_mm << ","
       << pts[i].heat_era_pen_mm << ","
       << pts[i].efp_rha_pen_mm << "]";
  }
  os << "]}";
  return os.str();
}

}  // namespace ms
