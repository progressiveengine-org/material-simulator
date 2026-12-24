// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/press_multilayer_v3_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>

namespace ms {

namespace {
double clampV(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));
}

double hashS(int s) {
  const double v = std::sin(static_cast<double>(s) * 29.3 + 11.7) * 43758.5453;
  return (v - std::floor(v)) * 2.0 - 1.0;
}

struct LayerMatProps {
  double e_mpa;
  double fail_mpa;
  double ae_khz;
  bool brittle;
};

LayerMatProps propsOf(PressLayerMaterial m) {
  switch (m) {
    case PressLayerMaterial::TemperedGlass:   return {72000.0, 260.0, 285.0, true};
    case PressLayerMaterial::RubberNR:        return {18.0,    95.0,  22.0,  false};
    case PressLayerMaterial::PineWood:        return {11000.0, 42.0,  68.0,  true};
    case PressLayerMaterial::ConcreteC30:     return {33000.0, 38.0,  145.0, true};
    case PressLayerMaterial::AlHoneycomb:     return {1200.0,  12.5,  85.0,  false};
    case PressLayerMaterial::HollowSteelTube: return {205000.0, 420.0, 190.0, false};
    default:                                  return {205000.0, 860.0, 210.0, false};
  }
}
}  // namespace

PressMultilayerV3Solver::PressMultilayerV3Solver(const PressV3Config& cfg) : cfg_(cfg) {
  reset();
}

void PressMultilayerV3Solver::configure(const PressV3Config& cfg) {
  cfg_ = cfg;
  reset();
}

void PressMultilayerV3Solver::reset() {
  time_s_ = 0.0;
  platen_y_ = 0.22;
  blocks_.clear();
  bursts_.clear();
  summary_ = {};

  PressLayerMaterial stack[4] = {
      PressLayerMaterial::PineWood,
      PressLayerMaterial::RubberNR,
      PressLayerMaterial::TemperedGlass,
      PressLayerMaterial::Steel4340,
  };
  if (cfg_.assembly_preset == 1) {
    stack[0] = PressLayerMaterial::ConcreteC30;
    stack[1] = PressLayerMaterial::AlHoneycomb;
    stack[2] = PressLayerMaterial::HollowSteelTube;
    stack[3] = PressLayerMaterial::TemperedGlass;
  }

  // Build 4 stacked layers x 9 sub-blocks (3x3) = 36 3D destructible multilayer pieces!
  for (int ly = 0; ly < 4; ++ly) {
    for (int iz = -1; iz <= 1; ++iz) {
      for (int ix = -1; ix <= 1; ++ix) {
        PressLayerBlock3D b{};
        b.layer_idx = ly;
        b.mat = stack[ly];
        b.x = static_cast<double>(ix) * 0.056;
        b.y = 0.028 + static_cast<double>(ly) * 0.052;
        b.z = static_cast<double>(iz) * 0.056;
        b.sx = 0.052; b.sy = 0.048; b.sz = 0.052;
        blocks_.push_back(b);
      }
    }
  }
  (void)step(0.04);
}

PressV3Summary PressMultilayerV3Solver::step(double dt_s) {
  const double slow = clampV(cfg_.slowmo_scale, 0.001, 2.0);
  const double dt = clampV(dt_s, 0.004, 0.06) * std::max(0.05, slow);
  time_s_ += dt;

  const double max_t = clampV(cfg_.tonnage_limit_t, 50.0, 2500.0);
  const double spd = clampV(cfg_.platen_speed_mm_s, 2.0, 120.0) * 1.0e-3;
  const double punch_conc = (cfg_.punch_profile == 1) ? 1.85 : (cfg_.punch_profile == 2 ? 2.15 : 1.0);

  if (!summary_.stalled_at_limit) {
    platen_y_ = std::max(0.045, platen_y_ - spd * dt * 2.1);
  }
  const double eps_global = clampV((0.22 - platen_y_) / 0.22, 0.0, 0.78);

  // Series stack compliance: softer layers compress first, transferring stress across interfaces!
  double peak_sig = 0.0;
  double force_t = 0.0;
  bool layer_broken[4] = {false, false, false, false};

  const double stack_stress = clampV((28.0 + 2800.0 * eps_global * eps_global * 2.4) * punch_conc, 5.0, 1250.0);
  force_t = (stack_stress * 1.0e6 * 0.012) / 9806.65;
  const bool stalled = (force_t >= max_t);
  const double clamped_t = std::min(force_t, max_t);
  const double eff_stress = (clamped_t * 9806.65) / (0.012 * 1.0e6);

  for (std::size_t i = 0; i < blocks_.size(); ++i) {
    auto& b = blocks_[i];
    const auto mp = propsOf(b.mat);
    const double loc_sig = eff_stress * (1.0 + 0.12 * std::abs(hashS(static_cast<int>(i))));
    b.stress_mpa = loc_sig;
    b.strain = clampV(loc_sig / std::max(10.0, mp.e_mpa), 0.0, 0.65);
    peak_sig = std::max(peak_sig, loc_sig);

    if (!b.shattered && loc_sig >= mp.fail_mpa) {
      b.damage = clampV(b.damage + (mp.brittle ? 1.0 : 0.45), 0.0, 1.0);
      if (b.damage >= 0.92) {
        b.shattered = true;
        const double ang = std::atan2(b.z, b.x) + 0.3 * hashS(static_cast<int>(i) + 13);
        const double sp = mp.brittle ? (1.9 + 1.4 * std::abs(hashS(static_cast<int>(i) + 41))) : 0.35;
        b.vx = std::cos(ang) * sp;
        b.vy = mp.brittle ? 0.65 : 0.1;
        b.vz = std::sin(ang) * sp;
        if (bursts_.size() < 48) {
          const double db = clampV(68.0 + 28.0 * std::log10(1.0 + mp.fail_mpa * 0.1), 65.0, 126.0);
          bursts_.push_back({time_s_ * 1000.0, mp.ae_khz, db, b.layer_idx});
        }
      }
    }

    if (b.shattered) {
      layer_broken[b.layer_idx] = true;
      b.vy -= 9.81 * dt;
      b.x += b.vx * dt;
      b.y = std::max(0.015, b.y + b.vy * dt);
      b.z += b.vz * dt;
    } else {
      const double y_frac = (static_cast<double>(b.layer_idx) + 0.5) / 4.0;
      b.y = y_frac * platen_y_;
      b.sy = 0.048 * (1.0 - 0.68 * eps_global);
      const double bulge = 1.0 + 0.38 * eps_global * (b.mat == PressLayerMaterial::RubberNR ? 1.8 : 0.6);
      b.sx = 0.052 * bulge;
      b.sz = 0.052 * bulge;
    }
  }

  int brk_layers = 0;
  for (bool fl : layer_broken) if (fl) ++brk_layers;
  double max_db = 0.0;
  for (const auto& ae : bursts_) max_db = std::max(max_db, ae.energy_db);

  summary_.sim_time_ms = time_s_ * 1000.0;
  summary_.platen_y_mm = platen_y_ * 1000.0;
  summary_.force_tons = clamped_t;
  summary_.peak_stress_mpa = peak_sig;
  summary_.absorbed_energy_kj += clamped_t * 9.80665 * spd * dt * 2.1;
  summary_.shattered_layers = brk_layers;
  summary_.total_layers = 4;
  summary_.acoustic_bursts = static_cast<int>(bursts_.size());
  summary_.peak_ae_db = max_db;
  summary_.slip_mm = eps_global * 4.8 * (cfg_.punch_profile > 0 ? 1.9 : 0.6);
  summary_.stalled_at_limit = stalled;
  return summary_;
}

std::string PressMultilayerV3Solver::acousticLogJson() const {
  std::ostringstream os;
  os << "{\"bursts\":[";
  for (std::size_t i = 0; i < bursts_.size(); ++i) {
    if (i > 0) os << ',';
    char b[96];
    std::snprintf(b, sizeof(b), "{\"t_ms\":%.1f,\"khz\":%.1f,\"db\":%.1f,\"layer\":%d}",
                  bursts_[i].time_ms, bursts_[i].freq_khz, bursts_[i].energy_db, bursts_[i].layer_idx);
    os << b;
  }
  os << "]}";
  return os.str();
}

}  // namespace ms
