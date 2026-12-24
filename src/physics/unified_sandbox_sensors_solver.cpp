// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/unified_sandbox_sensors_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>

#include "materials/material_spec.h"

namespace ms {

namespace {
double clampVal(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));
}

double materialYieldMpa(std::string_view mat_id) {
  if (const auto* m = findSeedMaterial(mat_id)) {
    return std::max(2.0, m->yield_strength_pa * 1.0e-6);
  }
  return 320.0;
}

double materialYoungsGpa(std::string_view mat_id) {
  if (const auto* m = findSeedMaterial(mat_id)) {
    return std::max(0.5, m->youngs_modulus_pa * 1.0e-9);
  }
  return 110.0;
}
}  // namespace

SandboxEmitterKind parseSandboxEmitterKind(std::string_view name) noexcept {
  if (name == "press" || name == "hydraulic") return SandboxEmitterKind::HydraulicPress;
  if (name == "cannon" || name == "impact") return SandboxEmitterKind::CannonStrike;
  if (name == "blast" || name == "explosion") return SandboxEmitterKind::BlastCharge;
  if (name == "laser" || name == "fire") return SandboxEmitterKind::LaserTorch;
  if (name == "water" || name == "jet") return SandboxEmitterKind::WaterJet;
  if (name == "magnet") return SandboxEmitterKind::NeodymiumMagnet;
  return SandboxEmitterKind::HydraulicPress;
}

UnifiedSandboxSensorsSolver::UnifiedSandboxSensorsSolver() {
  loadTemplate("ab_material_duel");
}

void UnifiedSandboxSensorsSolver::loadTemplate(std::string_view template_id) {
  template_id_ = std::string(template_id.empty() ? "ab_material_duel" : template_id);
  reset();
}

void UnifiedSandboxSensorsSolver::setAbMaterials(std::string_view mat_a, std::string_view mat_b) {
  if (!mat_a.empty()) mat_a_ = std::string(mat_a);
  if (!mat_b.empty()) mat_b_ = std::string(mat_b);
  reset();
}

void UnifiedSandboxSensorsSolver::setEmitter(SandboxEmitterKind emitter, double intensity) {
  emitter_ = emitter;
  intensity_ = clampVal(intensity, 0.2, 4.0);
}

int UnifiedSandboxSensorsSolver::addObject(std::string_view kind, std::string_view mat_id, double x, double y, double z) {
  SandboxObject3D o{};
  o.id = next_id_++;
  o.kind = std::string(kind.empty() ? "brick" : kind);
  o.material_id = std::string(mat_id.empty() ? mat_a_ : mat_id);
  o.x = x; o.y = y; o.z = z;
  o.sx = (o.kind == "beam" || o.kind == "armor") ? 0.24 : 0.12;
  o.sy = (o.kind == "glass") ? 0.20 : 0.09;
  o.sz = (o.kind == "glass") ? 0.025 : 0.12;
  o.side_ab = (x < 0.0) ? 1 : 2;
  objs_.push_back(o);
  return o.id;
}

void UnifiedSandboxSensorsSolver::reset() {
  time_s_ = 0.0;
  next_id_ = 1;
  objs_.clear();
  history_.clear();
  summary_ = {};

  if (template_id_ == "tank_on_bridge") {
    // Mega-Scene: Armored hull sitting on 5 concrete bridge spans + glass blast shield!
    for (int i = -2; i <= 2; ++i) {
      addObject("beam", "concrete_c30_37", i * 0.22, 0.08, 0.0);
    }
    addObject("armor", "steel_4340_drivetrain", 0.0, 0.22, 0.0);
    addObject("glass", "glass_soda_lime", -0.32, 0.22, 0.0);
    emitter_ = SandboxEmitterKind::CannonStrike;
  } else if (template_id_ == "quake_tower") {
    for (int row = 0; row < 4; ++row) {
      addObject("brick", "clay_brick_common", -0.14, 0.06 + row * 0.10, 0.0);
      addObject("brick", "concrete_c30_37", 0.14, 0.06 + row * 0.10, 0.0);
    }
    emitter_ = SandboxEmitterKind::BlastCharge;
  } else {
    // Side-by-Side A/B Material Comparison Arena! (Material A on Left x=-0.22 vs Material B on Right x=+0.22)
    for (int row = 0; row < 3; ++row) {
      SandboxObject3D a{};
      a.id = next_id_++;
      a.kind = "specimen_A";
      a.material_id = mat_a_;
      a.x = -0.22; a.y = 0.06 + row * 0.10; a.z = 0.0;
      a.sx = 0.16; a.sy = 0.085; a.sz = 0.16;
      a.side_ab = 1;
      objs_.push_back(a);

      SandboxObject3D b{};
      b.id = next_id_++;
      b.kind = "specimen_B";
      b.material_id = mat_b_;
      b.x = 0.22; b.y = 0.06 + row * 0.10; b.z = 0.0;
      b.sx = 0.16; b.sy = 0.085; b.sz = 0.16;
      b.side_ab = 2;
      objs_.push_back(b);
    }
  }
  (void)step(0.04);
}

UnifiedSandboxSummary UnifiedSandboxSensorsSolver::step(double dt_s) {
  const double dt = clampVal(dt_s, 0.004, 0.05);
  time_s_ += dt;

  const double load_wave = intensity_ * (0.45 + 0.55 * std::sin(time_s_ * 2.4) * std::sin(time_s_ * 2.4) + 0.18 * std::min(4.0, time_s_));
  double peak_a = 0.0, peak_b = 0.0, peak_t = 293.15;
  double min_sf_a = 100.0, min_sf_b = 100.0;
  double strain_a = 0.0;
  int failed = 0;

  for (auto& o : objs_) {
    const double sy = materialYieldMpa(o.material_id);
    const double E_gpa = materialYoungsGpa(o.material_id);
    double applied_mpa = 220.0 * load_wave;
    double heat_rate = 0.0;
    if (emitter_ == SandboxEmitterKind::CannonStrike || emitter_ == SandboxEmitterKind::BlastCharge) {
      applied_mpa = 480.0 * load_wave;
      heat_rate = 110.0 * intensity_;
    } else if (emitter_ == SandboxEmitterKind::LaserTorch) {
      applied_mpa = 140.0 * load_wave;
      heat_rate = 420.0 * intensity_;
    } else if (emitter_ == SandboxEmitterKind::WaterJet) {
      applied_mpa = 95.0 * load_wave;
      o.temp_k = std::max(288.0, o.temp_k - 40.0 * dt);
    }
    o.temp_k = clampVal(o.temp_k + heat_rate * dt, 285.0, 2400.0);
    const double thermal_soft = clampVal(1.0 - (o.temp_k - 293.15) / 1600.0, 0.25, 1.0);
    const double eff_sy = sy * thermal_soft;

    o.stress_mpa = applied_mpa;
    o.strain_pct = (applied_mpa / std::max(500.0, E_gpa * 1000.0)) * 100.0;
    o.safety_factor = clampVal(eff_sy / std::max(1.0, applied_mpa), 0.1, 99.0);
    if (o.safety_factor < 1.0) {
      o.damage = clampVal(o.damage + (1.0 - o.safety_factor) * 0.55 * dt, 0.0, 1.0);
    }
    if (o.damage >= 0.85) {
      o.failed = true;
      o.vy -= 4.5 * dt;
      o.y = std::max(0.03, o.y + o.vy * dt);
      ++failed;
    }

    if (o.side_ab == 1) {
      peak_a = std::max(peak_a, o.stress_mpa);
      min_sf_a = std::min(min_sf_a, o.safety_factor);
      strain_a = std::max(strain_a, o.strain_pct);
    } else {
      peak_b = std::max(peak_b, o.stress_mpa);
      min_sf_b = std::min(min_sf_b, o.safety_factor);
    }
    peak_t = std::max(peak_t, o.temp_k);
  }

  history_.push_back({time_s_, peak_a, peak_b, peak_t, strain_a});
  if (history_.size() > 120) history_.erase(history_.begin());

  summary_.sim_time_s = time_s_;
  summary_.object_count = static_cast<int>(objs_.size());
  summary_.failed_count = failed;
  summary_.sensor_samples = static_cast<int>(history_.size());
  summary_.peak_stress_a_mpa = peak_a;
  summary_.peak_stress_b_mpa = peak_b;
  summary_.peak_temp_k = peak_t;
  summary_.min_sf_a = (min_sf_a < 99.0) ? min_sf_a : 0.0;
  summary_.min_sf_b = (min_sf_b < 99.0) ? min_sf_b : 0.0;
  summary_.winner_ab = (summary_.min_sf_a >= summary_.min_sf_b) ? mat_a_ : mat_b_;
  return summary_;
}

std::string UnifiedSandboxSensorsSolver::sensorHistoryJson() const {
  std::ostringstream os;
  os << "{\"samples\":[";
  const std::size_t start = (history_.size() > 48) ? (history_.size() - 48) : 0;
  for (std::size_t i = start; i < history_.size(); ++i) {
    if (i > start) os << ',';
    const auto& r = history_[i];
    char b[128];
    std::snprintf(b, sizeof(b), "{\"t\":%.2f,\"sa\":%.1f,\"sb\":%.1f,\"tk\":%.1f,\"ep\":%.3f}",
                  r.time_s, r.stress_a_mpa, r.stress_b_mpa, r.temp_a_k, r.strain_a_pct);
    os << b;
  }
  os << "]}";
  return os.str();
}

std::string UnifiedSandboxSensorsSolver::exportSceneJson() const {
  std::ostringstream os;
  os << "{\"format\":\"msscene.v1\",\"template\":\"" << template_id_
     << "\",\"mat_a\":\"" << mat_a_ << "\",\"mat_b\":\"" << mat_b_
     << "\",\"objects\":[";
  for (std::size_t i = 0; i < objs_.size(); ++i) {
    if (i > 0) os << ',';
    const auto& o = objs_[i];
    char b[200];
    std::snprintf(b, sizeof(b), "{\"id\":%d,\"kind\":\"%s\",\"mat\":\"%s\",\"x\":%.3f,\"y\":%.3f,\"z\":%.3f,\"sf\":%.2f}",
                  o.id, o.kind.c_str(), o.material_id.c_str(), o.x, o.y, o.z, o.safety_factor);
    os << b;
  }
  os << "]}";
  return os.str();
}

std::string UnifiedSandboxSensorsSolver::exportSensorsCsv() const {
  std::ostringstream os;
  os << "time_s,stress_a_mpa,stress_b_mpa,temp_k,strain_pct\n";
  for (const auto& r : history_) {
    char b[96];
    std::snprintf(b, sizeof(b), "%.4f,%.2f,%.2f,%.2f,%.4f\n",
                  r.time_s, r.stress_a_mpa, r.stress_b_mpa, r.temp_a_k, r.strain_a_pct);
    os << b;
  }
  return os.str();
}

}  // namespace ms
