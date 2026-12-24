// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/soft_fiber_rope_paper_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace ms {

SoftBodyScenario parseSoftBodyScenario(std::string_view name) noexcept {
  if (name == "rope" || name == "cable" || name == "wire") return SoftBodyScenario::SteelWireRopeSnap;
  if (name == "paper" || name == "cellulose") return SoftBodyScenario::WetDryPaperTear;
  if (name == "rubber" || name == "elastomer") return SoftBodyScenario::RubberElastomerShear;
  if (name == "contrast" || name == "compare" || name == "all") return SoftBodyScenario::FiveMaterialContrast;
  return SoftBodyScenario::KevlarBallisticWeave;
}

double SoftFiberRopePaper3DSolver::analyticalYarnWaveSpeedMs(double youngs_gpa, double density_kg_m3) noexcept {
  return std::sqrt((std::max(0.01, youngs_gpa) * 1.0e9) / std::max(100.0, density_kg_m3));
}

SoftFiberRopePaper3DSolver::SoftFiberRopePaper3DSolver(const SoftBodyConfig& cfg) {
  configure(cfg);
}

void SoftFiberRopePaper3DSolver::configure(const SoftBodyConfig& cfg) {
  cfg_ = cfg;
  cfg_.tension_or_impact = std::clamp(cfg_.tension_or_impact, 1.0, 450.0);
  cfg_.moisture_pct = std::clamp(cfg_.moisture_pct, 0.0, 100.0);
  cfg_.temp_c = std::clamp(cfg_.temp_c, -60.0, 220.0);
  reset();
}

void SoftFiberRopePaper3DSolver::reset() {
  time_s_ = 0.0;
  summary_ = {};
  initGeometry();
}

void SoftFiberRopePaper3DSolver::initGeometry() {
  nodes_.clear();
  if (cfg_.scenario == SoftBodyScenario::KevlarBallisticWeave) {
    // 10 x 10 woven aramid yarn mesh
    for (int iy = 0; iy < 10; ++iy) {
      for (int ix = 0; ix < 10; ++ix) {
        SoftNode3D n{};
        n.group = (ix + iy) % 2;
        n.x = (static_cast<double>(ix) / 9.0 - 0.5) * 0.90;
        n.y = (static_cast<double>(iy) / 9.0 - 0.5) * 0.90;
        n.z = 0.0;
        n.pinned = (ix == 0 || ix == 9 || iy == 0 || iy == 9);
        nodes_.push_back(n);
      }
    }
    summary_.wave_speed_m_s = analyticalYarnWaveSpeedMs(90.0, 1440.0);  // Kevlar 49 ~ 7905 m/s!
    summary_.modal_freq_hz = 540.0;
  } else if (cfg_.scenario == SoftBodyScenario::SteelWireRopeSnap) {
    // 7-strand helically twisted steel wire rope (14 nodes per strand = 98 nodes)
    for (int s = 0; s < 7; ++s) {
      const double a0 = (s == 0) ? 0.0 : (static_cast<double>(s - 1) * 1.0471975);
      const double rad = (s == 0) ? 0.0 : 0.065;
      for (int k = 0; k < 14; ++k) {
        const double u = static_cast<double>(k) / 13.0 - 0.5;
        const double twist = a0 + u * 8.0;
        SoftNode3D n{};
        n.group = s;
        n.x = u * 1.80;
        n.y = rad * std::cos(twist);
        n.z = rad * std::sin(twist);
        n.pinned = (k == 0 || k == 13);
        nodes_.push_back(n);
      }
    }
    summary_.wave_speed_m_s = analyticalYarnWaveSpeedMs(200.0, 7850.0);
    summary_.intact_strands = 7;
    summary_.modal_freq_hz = 1120.0;
  } else if (cfg_.scenario == SoftBodyScenario::WetDryPaperTear) {
    // 10 x 8 cellulose paper sheet with pre-notched Mode-III tear line
    for (int iy = 0; iy < 8; ++iy) {
      for (int ix = 0; ix < 10; ++ix) {
        SoftNode3D n{};
        n.group = (ix < 5) ? 0 : 1;
        n.x = (static_cast<double>(ix) / 9.0 - 0.5) * 0.85;
        n.y = (static_cast<double>(iy) / 7.0 - 0.5) * 0.65;
        n.z = 0.0;
        n.pinned = (ix == 0 || ix == 9);
        nodes_.push_back(n);
      }
    }
    summary_.wave_speed_m_s = analyticalYarnWaveSpeedMs(4.2, 800.0);
    summary_.modal_freq_hz = 210.0;
  } else if (cfg_.scenario == SoftBodyScenario::RubberElastomerShear) {
    // 8 x 6 hyperelastic rubber shear pad
    for (int iy = 0; iy < 6; ++iy) {
      for (int ix = 0; ix < 8; ++ix) {
        SoftNode3D n{};
        n.group = 2;
        n.x = (static_cast<double>(ix) / 7.0 - 0.5) * 0.80;
        n.y = (static_cast<double>(iy) / 5.0 - 0.5) * 0.45;
        n.z = 0.0;
        n.pinned = (iy == 0);
        nodes_.push_back(n);
      }
    }
    summary_.wave_speed_m_s = analyticalYarnWaveSpeedMs(0.04, 1150.0);
    summary_.modal_freq_hz = 85.0;
  } else {
    // Five-Material Contrast Arena: 0=Glass, 1=Rubber, 2=Paper, 3=Steel Cable, 4=Kevlar
    for (int mat = 0; mat < 5; ++mat) {
      for (int k = 0; k < 14; ++k) {
        const double u = static_cast<double>(k) / 13.0 - 0.5;
        SoftNode3D n{};
        n.group = mat;
        n.x = u * 1.40;
        n.y = 0.0;
        n.z = (static_cast<double>(mat) - 2.0) * 0.34;
        n.pinned = (k == 0 || k == 13);
        nodes_.push_back(n);
      }
    }
    summary_.wave_speed_m_s = analyticalYarnWaveSpeedMs(90.0, 1440.0);
    summary_.modal_freq_hz = 680.0;
  }
  summary_.total_nodes = static_cast<int>(nodes_.size());
}

SoftBodySummary SoftFiberRopePaper3DSolver::step(double dt_s) {
  const double dt = std::clamp(dt_s, 0.002, 0.05);
  time_s_ += dt;
  const double ramp = std::min(1.0, time_s_ / 1.6);

  int torn_count = 0;
  int newly_torn = 0;
  double peak_s = 0.0;
  double max_eps = 0.0;
  double whip = 0.0;

  if (cfg_.scenario == SoftBodyScenario::KevlarBallisticWeave) {
    // Ballistic projectile indents center of Kevlar 49 weave at v = tension_or_impact * 4.5 m/s
    const double v_proj = cfg_.tension_or_impact * 4.5;
    const double uts_kevlar = 3000.0;
    for (auto& n : nodes_) {
      if (n.pinned) continue;
      const double r = std::hypot(n.x, n.y);
      const double cone = std::exp(-r * r * 14.0) * ramp * (v_proj / 420.0) * 0.42;
      n.z = cone;
      n.strain = std::min(0.12, cone * 0.24);
      n.stress_mpa = n.strain * 90000.0;
      peak_s = std::max(peak_s, n.stress_mpa);
      max_eps = std::max(max_eps, n.strain);
      if (!n.torn && n.stress_mpa > uts_kevlar) {
        n.torn = true;
        ++newly_torn;
      }
      if (n.torn) {
        n.z += 0.18 * dt;
        ++torn_count;
      }
    }
    summary_.energy_absorbed_j = 0.5 * 0.008 * v_proj * v_proj * ramp;
  } else if (cfg_.scenario == SoftBodyScenario::SteelWireRopeSnap) {
    // Progressive strand-by-strand rupture & violent whip snapback!
    const double strand_uts_kn = 26.0;
    int intact = 7;
    for (int s = 0; s < 7; ++s) {
      const double strand_cap = strand_uts_kn * (0.85 + 0.06 * s);
      const double load_per_strand = (cfg_.tension_or_impact * ramp) / std::max(1, intact);
      if (load_per_strand > strand_cap) --intact;
    }
    summary_.intact_strands = std::max(0, intact);
    const double stress_per_strand = (cfg_.tension_or_impact * ramp * 1000.0) / std::max(15.0, 22.0 * std::max(1, summary_.intact_strands));
    peak_s = stress_per_strand;
    max_eps = std::min(0.18, stress_per_strand / 200000.0);
    // Elastic snapback velocity v_whip = sqrt(sigma^2 / (E * rho))
    whip = (summary_.intact_strands < 7)
        ? std::min(68.0, (stress_per_strand * 1.0e6) / std::sqrt(200.0e9 * 7850.0))
        : 0.0;

    for (auto& n : nodes_) {
      if (n.pinned) continue;
      const bool strand_broken = (n.group >= summary_.intact_strands);
      n.stress_mpa = strand_broken ? 0.0 : stress_per_strand;
      if (strand_broken && !n.torn) {
        n.torn = true;
        n.vx = (n.x >= 0.0 ? 1.0 : -1.0) * (1.8 + 0.06 * whip);
        n.vy = 1.4 * std::sin(n.group * 1.3 + n.x * 4.0);
        n.vz = 1.2 * std::cos(n.group * 1.7);
        ++newly_torn;
      }
      if (n.torn) {
        n.x += n.vx * dt;
        n.y += n.vy * dt + 0.25 * std::sin(time_s_ * 18.0 + n.group) * dt;
        n.z += n.vz * dt;
        n.vx *= 0.94;
        ++torn_count;
      }
    }
    summary_.energy_absorbed_j = cfg_.tension_or_impact * 1000.0 * max_eps * 0.45;
  } else if (cfg_.scenario == SoftBodyScenario::WetDryPaperTear) {
    // Cellulose hydrogen bonds lose up to 85% strength when moisture_pct -> 100%
    const double dry_uts_mpa = 52.0;
    const double eff_uts = dry_uts_mpa * (1.0 - 0.84 * (cfg_.moisture_pct / 100.0));
    const double app_mpa = cfg_.tension_or_impact * 0.65 * ramp;
    peak_s = app_mpa;
    max_eps = std::min(0.15, app_mpa / std::max(120.0, 4200.0 * (1.0 - 0.75 * cfg_.moisture_pct / 100.0)));
    for (auto& n : nodes_) {
      if (n.pinned) continue;
      const double crack_front = (app_mpa > eff_uts) ? std::min(1.0, (app_mpa - eff_uts) / std::max(5.0, eff_uts) + time_s_ * 0.35) : 0.0;
      const bool along_seam = (std::abs(n.x) < 0.14) && ((0.35 - n.y) < crack_front * 0.85);
      n.stress_mpa = app_mpa;
      if (along_seam && !n.torn) {
        n.torn = true;
        ++newly_torn;
      }
      if (n.torn) {
        n.x += (n.group == 0 ? -0.14 : 0.14) * dt;
        n.z += (n.group == 0 ? 0.12 : -0.12) * dt;
        ++torn_count;
      }
    }
    summary_.energy_absorbed_j = app_mpa * max_eps * 18.0;
  } else if (cfg_.scenario == SoftBodyScenario::RubberElastomerShear) {
    // Large-strain Ogden rubber shear + edge tearing
    const double gamma = std::min(1.65, (cfg_.tension_or_impact / 95.0) * ramp);
    max_eps = gamma;
    peak_s = 12.0 * gamma * (1.0 + 0.55 * gamma * gamma);
    for (auto& n : nodes_) {
      if (n.pinned) continue;
      const double h_norm = (n.y + 0.225) / 0.45;
      n.x = n.x + 0.0;  // keep base layout and add visual shear
      n.z = 0.22 * gamma * h_norm;
      n.stress_mpa = peak_s * h_norm;
      if (gamma > 1.25 && h_norm > 0.75 && !n.torn) {
        n.torn = true;
        ++newly_torn;
      }
      if (n.torn) ++torn_count;
    }
    summary_.energy_absorbed_j = peak_s * gamma * 35.0;
  } else {
    // 5-Material Side-by-Side Contrast: 0=Glass (shatters early), 1=Rubber (stretches huge),
    // 2=Paper (moisture-sensitive tear), 3=Steel Cable (high stress), 4=Kevlar (ultra-high UTS)
    static constexpr double kUts[5] = {65.0, 28.0, 42.0, 1450.0, 2950.0};
    static constexpr double kFlex[5] = {0.02, 0.48, 0.14, 0.06, 0.09};
    const double load_mpa = cfg_.tension_or_impact * 6.5 * ramp;
    for (auto& n : nodes_) {
      if (n.pinned) continue;
      const int g = std::clamp(n.group, 0, 4);
      const double uts = (g == 2) ? (kUts[2] * (1.0 - 0.8 * cfg_.moisture_pct / 100.0)) : kUts[g];
      n.stress_mpa = load_mpa * (g == 1 ? 0.08 : (g == 2 ? 0.18 : 1.0));
      const double sag = kFlex[g] * std::cos(n.x * 2.1) * ramp;
      n.y = -sag;
      peak_s = std::max(peak_s, n.stress_mpa);
      max_eps = std::max(max_eps, sag);
      if (n.stress_mpa > uts && std::abs(n.x) < 0.28 && !n.torn) {
        n.torn = true;
        ++newly_torn;
      }
      if (n.torn) {
        n.y -= 0.45 * dt;
        ++torn_count;
      }
    }
    summary_.energy_absorbed_j = load_mpa * max_eps * 24.0;
  }

  summary_.sim_time_s = time_s_;
  summary_.torn_fibers = torn_count;
  summary_.peak_stress_mpa = peak_s;
  summary_.max_strain = max_eps;
  summary_.whip_recoil_m_s = whip;
  summary_.ruptured = (torn_count > 0);
  summary_.fracture_impulse = (newly_torn > 0) ? std::min(1.0, 0.25 + 0.12 * newly_torn) : 0.0;
  summary_.status = summary_.ruptured ? "COHESIVE FIBER / STRAND RUPTURE ACTIVE" : "XPBD CONTINUUM STRETCHING";
  return summary_;
}

std::string SoftFiberRopePaper3DSolver::statusJson() const {
  char buf[768];
  std::snprintf(
      buf,
      sizeof(buf),
      "{\"scenario\":%d,\"nodes\":%d,\"torn\":%d,\"intact_strands\":%d,"
      "\"peak_stress_mpa\":%.1f,\"max_strain\":%.3f,\"whip_m_s\":%.1f,"
      "\"wave_speed_m_s\":%.0f,\"energy_j\":%.1f,\"modal_freq_hz\":%.1f,"
      "\"fracture_impulse\":%.3f,\"ruptured\":%s,\"status\":\"%s\"}",
      static_cast<int>(cfg_.scenario),
      summary_.total_nodes,
      summary_.torn_fibers,
      summary_.intact_strands,
      summary_.peak_stress_mpa,
      summary_.max_strain,
      summary_.whip_recoil_m_s,
      summary_.wave_speed_m_s,
      summary_.energy_absorbed_j,
      summary_.modal_freq_hz,
      summary_.fracture_impulse,
      summary_.ruptured ? "true" : "false",
      summary_.status.c_str());
  return std::string(buf);
}

}  // namespace ms
