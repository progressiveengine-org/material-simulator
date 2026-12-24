// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/interactive_crt_v5_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace ms {

namespace {
constexpr double kMe = 9.1093837015e-31;
constexpr double kQe = 1.602176634e-19;
constexpr double kC0 = 2.99792458e8;
constexpr double kPi = 3.14159265358979323846;
}  // namespace

CrtTestPattern parseCrtTestPattern(std::string_view name) noexcept {
  if (name == "grid" || name == "crosshatch") return CrtTestPattern::CrosshatchGrid;
  if (name == "scope" || name == "oscilloscope" || name == "lissajous") return CrtTestPattern::OscilloscopeLissajous;
  if (name == "thermal" || name == "spectrum") return CrtTestPattern::ThermalSpectrum;
  return CrtTestPattern::SmpteColorBars;
}

double InteractiveCrtV5Solver::analyticalLorentzRadiusMm(double anode_kv, double b_field_mt) noexcept {
  const double kv = std::clamp(anode_kv, 1.0, 200.0);
  const double b_t = std::max(1e-6, std::abs(b_field_mt) * 1.0e-3);
  const double gamma = 1.0 + (kv * 1000.0) / 510998.95;
  const double beta = std::sqrt(std::max(0.0, 1.0 - 1.0 / (gamma * gamma)));
  const double p = gamma * kMe * beta * kC0;
  return (p / (kQe * b_t)) * 1000.0;
}

InteractiveCrtV5Solver::InteractiveCrtV5Solver(const CrtV5Config& cfg) {
  configure(cfg);
}

void InteractiveCrtV5Solver::configure(const CrtV5Config& cfg) {
  cfg_ = cfg;
  cfg_.anode_kv = std::clamp(cfg_.anode_kv, 10.0, 35.0);
  cfg_.magnet_x = std::clamp(cfg_.magnet_x, -0.22, 0.22);
  cfg_.magnet_y = std::clamp(cfg_.magnet_y, -0.16, 0.16);
  cfg_.magnet_strength_mt = std::clamp(cfg_.magnet_strength_mt, 0.0, 450.0);
  reset();
}

void InteractiveCrtV5Solver::setMagnet(double x_m, double y_m, double strength_mt) noexcept {
  cfg_.magnet_x = std::clamp(x_m, -0.22, 0.22);
  cfg_.magnet_y = std::clamp(y_m, -0.16, 0.16);
  cfg_.magnet_strength_mt = std::clamp(strength_mt, 0.0, 450.0);
  residual_mag_mt_ = std::max(residual_mag_mt_, cfg_.magnet_strength_mt * 0.28);
}

void InteractiveCrtV5Solver::triggerDegauss() noexcept {
  degauss_timer_s_ = 2.4;  // 2.4 s decaying 60 Hz AC hysteresis demagnetization envelope
}

void InteractiveCrtV5Solver::triggerVacuumImplosion() {
  if (imploded_) return;
  imploded_ = true;
  implosion_t_s_ = 0.0;
  shards_.clear();
  // Create 48 thick lead-barium CRT faceplate glass shards sucked inward by 1 atm vacuum!
  for (int iy = 0; iy < 6; ++iy) {
    for (int ix = 0; ix < 8; ++ix) {
      const double u = (static_cast<double>(ix) + 0.5) / 8.0 - 0.5;
      const double v = (static_cast<double>(iy) + 0.5) / 6.0 - 0.5;
      CrtGlassShard3D sh{};
      sh.x = u * 0.42;
      sh.y = v * 0.30;
      sh.z = 0.22;
      // Initial inward implosion toward evacuated gun neck (0, 0, -0.05) at ~2.8 m/s visual scale
      sh.vx = -sh.x * 5.2;
      sh.vy = -sh.y * 5.2;
      sh.vz = -2.4 - 0.6 * std::cos(u * 4.0);
      sh.size_m = 0.032;
      shards_.push_back(sh);
    }
  }
}

void InteractiveCrtV5Solver::reset() {
  time_s_ = 0.0;
  degauss_timer_s_ = 0.0;
  residual_mag_mt_ = cfg_.magnet_strength_mt * 0.28;
  implosion_t_s_ = 0.0;
  imploded_ = false;
  shards_.clear();
  updatePhosphorAndBeams();
}

void InteractiveCrtV5Solver::updatePhosphorAndBeams() {
  const double gamma = 1.0 + (cfg_.anode_kv * 1000.0) / 510998.95;
  const double beta = std::sqrt(std::max(0.0, 1.0 - 1.0 / (gamma * gamma)));
  const double degauss_ac = (degauss_timer_s_ > 0.0)
      ? (18.0 * std::exp(-(2.4 - degauss_timer_s_) * 1.45) * std::sin(2.0 * kPi * 12.0 * time_s_))
      : 0.0;
  const double eff_b_mt = cfg_.magnet_strength_mt + residual_mag_mt_ + std::abs(degauss_ac);

  // Phosphor screen: 16x12 RGB grid at z = +0.22 m
  constexpr int kNx = 16;
  constexpr int kNy = 12;
  phosphor_.resize(static_cast<std::size_t>(kNx * kNy));
  double sum_purity = 0.0;

  for (int iy = 0; iy < kNy; ++iy) {
    for (int ix = 0; ix < kNx; ++ix) {
      const double u = (static_cast<double>(ix) + 0.5) / static_cast<double>(kNx);
      const double v = (static_cast<double>(iy) + 0.5) / static_cast<double>(kNy);
      const double sx = (u - 0.5) * 0.42;
      const double sy = (v - 0.5) * 0.30;

      // Base test pattern RGB
      double r = 0.1, g = 0.1, b = 0.12;
      if (cfg_.pattern == CrtTestPattern::SmpteColorBars) {
        const int bar = std::min(6, static_cast<int>(u * 7.0));
        static constexpr double kBars[7][3] = {
            {0.82, 0.82, 0.82}, {0.88, 0.84, 0.12}, {0.10, 0.82, 0.86},
            {0.14, 0.80, 0.18}, {0.82, 0.16, 0.84}, {0.86, 0.14, 0.16}, {0.14, 0.22, 0.88}
        };
        r = kBars[bar][0]; g = kBars[bar][1]; b = kBars[bar][2];
      } else if (cfg_.pattern == CrtTestPattern::CrosshatchGrid) {
        const bool line = (ix % 3 == 0) || (iy % 3 == 0);
        r = line ? 0.92 : 0.06; g = line ? 0.96 : 0.08; b = line ? 1.00 : 0.12;
      } else if (cfg_.pattern == CrtTestPattern::OscilloscopeLissajous) {
        const double wave_y = 0.5 + 0.34 * std::sin(u * 4.0 * kPi + time_s_ * 3.5);
        const double d = std::abs(v - wave_y);
        const double glow = std::exp(-d * d * 95.0);
        r = 0.08 + 0.15 * glow; g = 0.14 + 0.95 * glow; b = 0.10 + 0.35 * glow;
      } else {
        r = u; g = std::sin(u * kPi); b = 1.0 - u;
      }

      // Shadow-mask magnetic purity distortion from external Neodymium dipole + residual magnetization + degauss wobble
      const double dx = sx - cfg_.magnet_x;
      const double dy = sy - cfg_.magnet_y;
      const double dist2 = dx * dx + dy * dy + 0.008;
      const double b_local = (cfg_.magnet_strength_mt * 0.009) / dist2 + residual_mag_mt_ * 0.18 + degauss_ac * 0.5;
      const double shift_mm = std::min(18.0, std::abs(b_local) * 0.085 / std::max(0.25, beta));
      sum_purity += std::min(100.0, shift_mm * 9.5);

      if (shift_mm > 0.35) {
        // Hue rotation mimics beam landing on wrong RGB phosphor stripe behind shadow mask!
        const double ph = std::min(3.14, shift_mm * 0.38);
        const double nr = r * std::abs(std::cos(ph)) + g * std::abs(std::sin(ph));
        const double ng = g * std::abs(std::cos(ph + 1.05)) + b * std::abs(std::sin(ph));
        const double nb = b * std::abs(std::cos(ph + 2.10)) + r * std::abs(std::sin(ph));
        r = std::clamp(nr, 0.0, 1.0);
        g = std::clamp(ng, 0.0, 1.0);
        b = std::clamp(nb, 0.0, 1.0);
      }

      if (imploded_) {
        r *= 0.04; g *= 0.04; b *= 0.06;
      }

      auto& cell = phosphor_[static_cast<std::size_t>(iy * kNx + ix)];
      cell.x = sx;
      cell.y = sy;
      cell.z = 0.22;
      cell.r = r;
      cell.g = g;
      cell.b = b;
      cell.purity_shift_mm = shift_mm;
    }
  }

  // Build 3 live RGB relativistic electron beams from cathode (-0.28) -> yoke (-0.06) -> screen (+0.22)
  beams_.clear();
  const double scan_x = 0.15 * std::sin(time_s_ * 5.2);
  const double scan_y = 0.10 * std::cos(time_s_ * 3.1);
  const double mag_defl_x = (cfg_.magnet_strength_mt * 0.00028) * (cfg_.magnet_y >= 0.0 ? 1.0 : -1.0);
  const double mag_defl_y = (cfg_.magnet_strength_mt * 0.00024) * (cfg_.magnet_x >= 0.0 ? -1.0 : 1.0);
  const double wob = degauss_ac * 0.0018;

  for (int gun = 0; gun < 3; ++gun) {
    CrtBeamRay3D ray{};
    ray.gun = gun;
    const double gun_off = (gun - 1) * 0.012;
    for (int s = 0; s <= 12; ++s) {
      const double t = static_cast<double>(s) / 12.0;
      const double z = -0.28 + 0.50 * t;
      const double bend = std::max(0.0, (t - 0.35) / 0.65);
      const double b2 = bend * bend;
      const double x = gun_off * (1.0 - bend * 0.7) + (scan_x + mag_defl_x + wob) * b2;
      const double y = (scan_y + mag_defl_y - wob * 0.6) * b2;
      ray.points.push_back({x, y, z});
    }
    beams_.push_back(std::move(ray));
  }

  summary_.sim_time_s = time_s_;
  summary_.beta_vc = beta;
  summary_.gamma_rel = gamma;
  summary_.larmor_radius_mm = analyticalLorentzRadiusMm(cfg_.anode_kv, std::max(1.0, eff_b_mt));
  summary_.beam_deflection_mm = std::hypot(mag_defl_x + wob, mag_defl_y) * 1000.0;
  summary_.color_purity_error_pct = sum_purity / static_cast<double>(kNx * kNy);
  summary_.degauss_field_mt = std::abs(degauss_ac);
  summary_.residual_magnetization_mt = residual_mag_mt_;
  summary_.vacuum_pa = imploded_ ? 101325.0 : 1.0e-5;
  summary_.shard_count = static_cast<int>(shards_.size());
  summary_.imploded = imploded_;
  if (imploded_) {
    summary_.status = "VACUUM IMPLOSION (101.3 kPa BREACH)";
  } else if (degauss_timer_s_ > 0.0) {
    summary_.status = "60 Hz DEGAUSS COIL ACTIVE";
  } else if (summary_.color_purity_error_pct > 15.0) {
    summary_.status = "SHADOW-MASK MAGNETIZED (COLOR PURITY SHIFT)";
  } else {
    summary_.status = "CRT NOMINAL (RELATIVISTIC RGB LOCK)";
  }
}

CrtV5Summary InteractiveCrtV5Solver::step(double dt_s) {
  const double dt = std::clamp(dt_s, 0.002, 0.10);
  time_s_ += dt;

  if (degauss_timer_s_ > 0.0) {
    degauss_timer_s_ = std::max(0.0, degauss_timer_s_ - dt);
    residual_mag_mt_ = std::max(0.0, residual_mag_mt_ * std::exp(-2.8 * dt));
  }

  if (imploded_) {
    implosion_t_s_ += dt;
    for (auto& sh : shards_) {
      // Phase 1 (<0.12s): violent vacuum implosion inward; Phase 2 (>=0.12s): rebound explosion outward + gravity
      if (implosion_t_s_ > 0.11 && implosion_t_s_ - dt <= 0.11) {
        sh.vx = -sh.vx * 1.15;
        sh.vy = -sh.vy * 0.95 + 0.8;
        sh.vz = -sh.vz * 1.05;
      }
      sh.vy -= 9.81 * dt;
      sh.x += sh.vx * dt;
      sh.y += sh.vy * dt;
      sh.z += sh.vz * dt;
      sh.rx += 5.5 * dt;
      sh.ry += 4.2 * dt;
      if (sh.y < -0.24) {
        sh.y = -0.24;
        sh.vy = -sh.vy * 0.25;
        sh.vx *= 0.72;
        sh.vz *= 0.72;
      }
    }
  }

  updatePhosphorAndBeams();
  return summary_;
}

std::string InteractiveCrtV5Solver::statusJson() const {
  char buf[640];
  std::snprintf(
      buf,
      sizeof(buf),
      "{\"anode_kv\":%.1f,\"beta_vc\":%.4f,\"gamma_rel\":%.4f,\"larmor_radius_mm\":%.2f,"
      "\"beam_deflection_mm\":%.2f,\"color_purity_error_pct\":%.1f,\"degauss_field_mt\":%.2f,"
      "\"residual_magnetization_mt\":%.2f,\"vacuum_pa\":%.2e,\"shard_count\":%d,"
      "\"imploded\":%s,\"status\":\"%s\"}",
      cfg_.anode_kv,
      summary_.beta_vc,
      summary_.gamma_rel,
      summary_.larmor_radius_mm,
      summary_.beam_deflection_mm,
      summary_.color_purity_error_pct,
      summary_.degauss_field_mt,
      summary_.residual_magnetization_mt,
      summary_.vacuum_pa,
      summary_.shard_count,
      summary_.imploded ? "true" : "false",
      summary_.status.c_str());
  return std::string(buf);
}

}  // namespace ms
