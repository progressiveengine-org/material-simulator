// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/ballistics_composite_v4_solver.h"

#include <algorithm>
#include <cmath>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;

double clampV(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));
}

double hashB(int s) {
  const double v = std::sin(static_cast<double>(s) * 41.2 + 7.9) * 43758.5453;
  return (v - std::floor(v)) * 2.0 - 1.0;
}
}  // namespace

AmmoClassV4 parseAmmoClassV4(std::string_view name) noexcept {
  if (name == "apfsds_du" || name == "du") return AmmoClassV4::ApfsdsDuSelfSharp;
  if (name == "apfsds_wha" || name == "wha") return AmmoClassV4::ApfsdsWhaRod;
  if (name == "he_frag" || name == "frag") return AmmoClassV4::HeFragMott3D;
  if (name == "thermobaric" || name == "blast") return AmmoClassV4::ThermobaricBlast;
  if (name == "nij_body_armor" || name == "nij" || name == "vest") return AmmoClassV4::NijRifleBodyArmor;
  return AmmoClassV4::TandemHeatAtgm;
}

BallisticsCompositeV4Solver::BallisticsCompositeV4Solver(const BallisticsV4Config& cfg) : cfg_(cfg) {
  reset();
}

void BallisticsCompositeV4Solver::configure(const BallisticsV4Config& cfg) {
  cfg_ = cfg;
  reset();
}

void BallisticsCompositeV4Solver::setCustomStack(std::vector<CompositeLayerSpec> stack) {
  if (!stack.empty()) layers_ = std::move(stack);
  time_ms_ = 0.0;
  evaluate();
}

void BallisticsCompositeV4Solver::reset() {
  time_ms_ = 0.0;
  layers_.clear();
  if (cfg_.armor_pack_preset == 1 || cfg_.ammo == AmmoClassV4::NijRifleBodyArmor) {
    // NIJ Level IV / GOST Br5 SAPI Plate: 9 mm B4C/SiC Ceramic Strike Face + 14 mm Dyneema UHMWPE + 6 mm Trauma Pad
    layers_ = {
        {ArmorLayerMat::CeramicSiC_JH2, 9.5, 0.0, 0.0},
        {ArmorLayerMat::KevlarUhmwpe, 14.0, 0.0, 0.0},
        {ArmorLayerMat::NeraRubberSteel, 6.0, 0.0, 0.0},
    };
  } else {
    // Modern Composite MBT Array: Heavy ERA + RHA Front + JH-2 SiC Ceramic + NERA Bulging Sandwich + RHA Back + Kevlar Spall Liner
    layers_ = {
        {ArmorLayerMat::EraHeavy, 35.0, 0.0, 0.0},
        {ArmorLayerMat::HhaSteel, 55.0, 0.0, 0.0},
        {ArmorLayerMat::CeramicSiC_JH2, 85.0, 0.0, 0.0},
        {ArmorLayerMat::NeraRubberSteel, 140.0, 0.0, 0.0},
        {ArmorLayerMat::RhaSteel, 160.0, 0.0, 0.0},
        {ArmorLayerMat::KevlarUhmwpe, 24.0, 0.0, 0.0},
    };
  }
  evaluate();
}

void BallisticsCompositeV4Solver::evaluate() {
  summary_ = {};
  summary_.sim_time_ms = time_ms_;
  frags_.clear();

  const double obliq_deg = clampV(cfg_.obliquity_deg, 0.0, 72.0);
  const double sec_obliq = 1.0 / std::max(0.30, std::cos(obliq_deg * kPi / 180.0));
  const double v_imp = clampV(cfg_.impact_vel_m_s, 300.0, 2200.0);
  const bool is_tandem = (cfg_.ammo == AmmoClassV4::TandemHeatAtgm);
  const bool is_du = (cfg_.ammo == AmmoClassV4::ApfsdsDuSelfSharp);
  const bool is_nij = (cfg_.ammo == AmmoClassV4::NijRifleBodyArmor || cfg_.armor_pack_preset == 1);

  // Raw penetration power in RHA equivalent [mm]
  double pen_rha = 0.0;
  if (is_tandem) {
    pen_rha = 980.0;  // 152 mm modern Tandem ATGM shaped-charge jet!
  } else if (is_du) {
    // Depleted Uranium adiabatic shear self-sharpening gives +11% penetration efficiency over WHA!
    pen_rha = 640.0 * std::pow(v_imp / 1650.0, 1.35) * 1.11;
  } else if (cfg_.ammo == AmmoClassV4::ApfsdsWhaRod) {
    pen_rha = 640.0 * std::pow(v_imp / 1650.0, 1.35);
  } else if (is_nij) {
    // .30-06 M2 AP (10.8 g @ 878 m/s) -> ~18 mm RHA equivalent
    pen_rha = 18.5 * std::pow(clampV(v_imp, 350.0, 1050.0) / 878.0, 1.45);
  } else if (cfg_.ammo == AmmoClassV4::HeFragMott3D) {
    pen_rha = 28.0 * std::pow(v_imp / 1400.0, 1.2);
  } else {
    pen_rha = 45.0;  // Thermobaric shock breach against structural concrete/light armor
  }

  // Evaluate layer-by-layer RHA-equivalent protection with JH-2 ceramic dwell, NERA bulging & Tandem ERA bypass!
  double total_rha_eq = 0.0;
  double rem_pen = pen_rha;
  double dwell_us = 0.0;
  double nera_disrupt = 0.0;
  bool era_stripped = false;

  for (auto& ly : layers_) {
    const double los_mm = ly.thickness_mm * sec_obliq;
    double em_rha = 1.0;
    if (ly.mat == ArmorLayerMat::HhaSteel) {
      em_rha = 1.22;
    } else if (ly.mat == ArmorLayerMat::CeramicSiC_JH2) {
      // Johnson-Holmquist JH-2 high Hugoniot Elastic Limit (12-16 GPa) interface dwell & shatter!
      em_rha = is_nij ? 1.55 : 1.72;
      dwell_us += clampV(ly.thickness_mm * 0.42, 2.0, 48.0);
    } else if (ly.mat == ArmorLayerMat::NeraRubberSteel) {
      // NERA bulging sandwich severely disrupts thin shaped-charge jets & yaws long rods!
      em_rha = is_tandem ? 1.48 : 0.72;
      nera_disrupt = is_tandem ? clampV(34.0 + obliq_deg * 0.45, 25.0, 68.0) : clampV(14.0 + obliq_deg * 0.25, 10.0, 32.0);
      ly.bulge_mm = clampV(los_mm * 0.22 * std::min(1.0, time_ms_ * 2.5 + 0.35), 2.0, 42.0);
    } else if (ly.mat == ArmorLayerMat::EraHeavy) {
      if (is_tandem) {
        // Precursor warhead detonates & clears ERA before main jet arrives -> ERA neutralized!
        em_rha = 0.12;
        era_stripped = true;
      } else {
        em_rha = 3.8;  // Heavy ERA defeats ~180-220 mm RHA of single KE/HEAT!
      }
    } else if (ly.mat == ArmorLayerMat::KevlarUhmwpe) {
      em_rha = is_nij ? 0.92 : 0.45;
    } else if (ly.mat == ArmorLayerMat::Ti6Al4V) {
      em_rha = 1.08;
    } else if (ly.mat == ArmorLayerMat::ConcreteUhpc) {
      em_rha = 0.24;
    }

    const double layer_rha = los_mm * em_rha;
    total_rha_eq += layer_rha;
    if (rem_pen > 0.0) {
      ly.damage_01 = clampV(rem_pen / std::max(1.0, layer_rha), 0.0, 1.0);
      rem_pen = std::max(0.0, rem_pen - layer_rha);
    } else {
      ly.damage_01 = 0.0;
    }
  }

  const bool perf = (pen_rha > total_rha_eq);
  const double v_res = perf ? v_imp * std::sqrt(clampV((pen_rha - total_rha_eq) / std::max(1.0, pen_rha), 0.02, 0.95)) : 0.0;

  // NIJ 0101.06 Body Armor Back-Face Signature (BFS) & Behind-Armor Blunt Thoracic Trauma (Viscous Criterion VC)
  const double energy_j = 0.5 * 0.0108 * v_imp * v_imp;
  const double bfs_mm = is_nij
      ? clampV((perf ? 68.0 : 14.0 + (pen_rha / std::max(1.0, total_rha_eq)) * 26.0) * (energy_j / 4160.0), 6.0, 90.0)
      : (perf ? 85.0 : 12.0);
  // Thoracic wall Viscous Criterion VC = V_max * C_max (VC > 1.0 m/s = >50% probability of severe rib/lung injury!)
  const double vc_ms = clampV((bfs_mm / 44.0) * 0.78, 0.05, 2.4);

  summary_.total_rha_equiv_mm = total_rha_eq;
  summary_.penetration_rha_mm = pen_rha;
  summary_.residual_vel_m_s = v_res;
  summary_.ceramic_dwell_us = dwell_us;
  summary_.nera_jet_disrupt_pct = nera_disrupt;
  summary_.era_stripped_by_precursor = era_stripped;
  summary_.perforated = perf;
  summary_.backface_bfs_mm = bfs_mm;
  summary_.thoracic_viscous_vc = vc_ms;
  if (is_nij) {
    summary_.nij_rating_status = (!perf && bfs_mm <= 44.0) ? "NIJ-IV / GOST-Br5 STOPPED (BFS <= 44 mm PASS)"
                                : (!perf ? "STOPPED BUT EXCESSIVE BLUNT TRAUMA (BFS > 44 mm)" : "PERFORATED — FATAL");
  } else {
    summary_.nij_rating_status = perf ? "COMPOSITE ARRAY PERFORATED — BEHIND-ARMOR SPALL" : "THREAT DEFEATED BY COMPOSITE ARRAY";
  }

  // Spawn 72 3D fragments (behind-armor spall cone OR 3D Mott HE-FRAG with ricochet)
  const double prog = clampV(time_ms_ / 1.8, 0.05, 1.6);
  const int n_f = (cfg_.ammo == AmmoClassV4::HeFragMott3D) ? 90 : (perf ? 64 : 28);
  for (int i = 0; i < n_f; ++i) {
    const double ang1 = hashB(i) * (perf ? 0.48 : 1.15);
    const double ang2 = hashB(i + 101) * kPi;
    const bool rico = (!perf || (cfg_.ammo == AmmoClassV4::HeFragMott3D && i % 4 == 0));
    const double dir_x = rico ? -0.75 : 1.0;
    const double sp = (rico ? 0.22 : 0.36) * prog * (0.5 + 0.5 * std::abs(hashB(i + 55)));
    frags_.push_back({(rico ? -0.10 : 0.16) + dir_x * sp,
                      std::sin(ang1) * std::cos(ang2) * sp * 0.8,
                      std::sin(ang1) * std::sin(ang2) * sp * 0.8,
                      dir_x * 450.0, 0.0, 0.0,
                      1150.0 - 350.0 * std::min(1.0, prog * 0.5), rico});
  }
  summary_.active_fragments = static_cast<int>(frags_.size());
}

BallisticsV4Summary BallisticsCompositeV4Solver::step(double dt_ms) {
  time_ms_ += clampV(dt_ms, 0.02, 0.25);
  evaluate();
  return summary_;
}

}  // namespace ms
