// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/cnc_voxel_chip_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <sstream>

namespace ms {

namespace {
double clampV(double v, double lo, double hi) { return std::max(lo, std::min(hi, v)); }
double hashC(int s) {
  const double v = std::sin(static_cast<double>(s) * 23.17 + 4.91) * 43758.5453;
  return (v - std::floor(v)) * 2.0 - 1.0;
}
}  // namespace

double CncVoxelChip3DSolver::analyticalMerchantShearAngleDeg(double friction_deg, double rake_deg) noexcept {
  return clampV(45.0 - 0.5 * friction_deg + 0.5 * rake_deg, 10.0, 52.0);
}

double CncVoxelChip3DSolver::analyticalSurfaceRoughnessRaUm(double feed_per_rev_mm, double nose_radius_mm) noexcept {
  const double f = std::max(0.005, feed_per_rev_mm);
  const double r = std::max(0.05, nose_radius_mm);
  return ((f * f) / (32.0 * r)) * 1000.0;  // mm -> um
}

CncVoxelChip3DSolver::CncVoxelChip3DSolver(const CncVoxelChipConfig& cfg) : cfg_(cfg) {
  reset();
}

void CncVoxelChip3DSolver::configure(const CncVoxelChipConfig& cfg) {
  cfg_ = cfg;
  reset();
}

void CncVoxelChip3DSolver::loadCustomGCode(std::string_view gcode_text) {
  path_.clear();
  std::istringstream is{std::string(gcode_text)};
  std::string line;
  double cx = -0.10, cz = -0.06, cd = 0.015;
  while (std::getline(is, line)) {
    if (line.find('G') == std::string::npos && line.find('X') == std::string::npos) continue;
    auto parseAxis = [&](char c, double cur) {
      const auto p = line.find(c);
      if (p == std::string::npos) return cur;
      return std::atof(line.c_str() + p + 1) * 0.001;  // mm -> m
    };
    cx = clampV(parseAxis('X', cx), -0.13, 0.13);
    cz = clampV(parseAxis('Y', parseAxis('Z', cz)), -0.09, 0.09);
    const double z_mm = (line.find('Z') != std::string::npos) ? std::atof(line.c_str() + line.find('Z') + 1) : -15.0;
    if (z_mm < 0.0) cd = clampV(-z_mm * 0.001, 0.004, 0.045);
    path_.push_back({cx, cz, cd});
  }
  if (path_.size() < 2) {
    path_ = {{-0.11, -0.06, 0.016}, {0.11, -0.06, 0.016}, {0.11, 0.0, 0.022},
             {-0.11, 0.0, 0.022},   {-0.11, 0.06, 0.028}, {0.11, 0.06, 0.028}};
  }
}

void CncVoxelChip3DSolver::reset() {
  time_s_ = 0.0;
  path_u_ = 0.0;
  voxels_.clear();
  chips_.clear();
  summary_ = {};
  loadCustomGCode("G01 X-110 Y-55 Z-14\nG01 X110 Y-55 Z-14\nG01 X110 Y0 Z-20\nG01 X-110 Y0 Z-20\nG01 X-110 Y55 Z-26\nG01 X110 Y55 Z-26\n");

  // 14 x 10 = 140 3D subtractive billet voxel columns (260 mm x 180 mm x 60 mm block)
  constexpr int kNx = 14;
  constexpr int kNz = 10;
  for (int iz = 0; iz < kNz; ++iz) {
    for (int ix = 0; ix < kNx; ++ix) {
      CncBilletVoxel3D v{};
      v.ix = ix; v.iz = iz;
      v.x = -0.13 + (static_cast<double>(ix) + 0.5) * (0.26 / kNx);
      v.z = -0.09 + (static_cast<double>(iz) + 0.5) * (0.18 / kNz);
      v.height_m = v.orig_height_m = 0.060;
      v.temp_k = 298.0;
      voxels_.push_back(v);
    }
  }
  (void)step(0.05);
}

CncVoxelChipSummary CncVoxelChip3DSolver::step(double dt_s) {
  const double dt = clampV(dt_s, 0.004, 0.05);
  time_s_ += dt;

  const double rpm = clampV(cfg_.spindle_rpm, 600.0, 18000.0);
  const double ap_mm = clampV(cfg_.depth_ap_mm, 0.4, 8.0);
  const double feed = clampV(cfg_.feed_mm_min, 80.0, 3200.0);
  const double fz = feed / (4.0 * rpm);  // 4-flute endmill feed/tooth (mm)

  // Material properties: kc (MPa), friction_deg, sparks?
  const double kc_mpa = (cfg_.material_idx == 1) ? 1850.0 : (cfg_.material_idx == 0 ? 2150.0 : (cfg_.material_idx == 2 ? 780.0 : 210.0));
  const double fric_deg = (cfg_.material_idx == 1) ? 34.0 : (cfg_.material_idx == 0 ? 30.0 : 22.0);
  const double shear_deg = analyticalMerchantShearAngleDeg(fric_deg, 10.0);
  const double fc_n = kc_mpa * ap_mm * fz * 1.42;
  const double cool_fac = cfg_.coolant_on ? 0.62 : 1.0;
  const double t_chip_k = clampV(300.0 + cool_fac * (0.36 * kc_mpa * std::pow(rpm / 3000.0, 0.32) * std::pow(ap_mm / 2.0, 0.25)), 310.0, 1650.0);
  const bool chatter = (ap_mm > 3.1 && rpm > 4200.0);
  const double ra_um = analyticalSurfaceRoughnessRaUm(fz * 4.0, 0.8) + (chatter ? 2.4 : 0.0);

  // Advance phantom 5-axis cutter smoothly along G-code waypoints
  path_u_ += dt * (0.28 + feed * 0.00035);
  const int n_seg = std::max(1, static_cast<int>(path_.size()) - 1);
  const double u_wrap = std::fmod(path_u_, static_cast<double>(n_seg));
  const int seg = std::clamp(static_cast<int>(u_wrap), 0, n_seg - 1);
  const double loc_t = u_wrap - static_cast<double>(seg);
  const double tx = path_[static_cast<std::size_t>(seg)].x + loc_t * (path_[static_cast<std::size_t>(seg + 1)].x - path_[static_cast<std::size_t>(seg)].x);
  const double tz = path_[static_cast<std::size_t>(seg)].z + loc_t * (path_[static_cast<std::size_t>(seg + 1)].z - path_[static_cast<std::size_t>(seg)].z);
  const double cut_d = std::max(ap_mm * 0.004, path_[static_cast<std::size_t>(seg)].depth_m);
  const double tool_rad = 0.024;

  // Subtractive voxel removal + heat conduction
  double rem_m3 = 0.0;
  const double cell_area = (0.26 / 14.0) * (0.18 / 10.0);
  bool cutting_now = false;
  for (auto& v : voxels_) {
    const double d = std::hypot(v.x - tx, v.z - tz);
    if (d < tool_rad) {
      const double target_h = clampV(v.orig_height_m - cut_d * (1.0 - 0.35 * (d / tool_rad)), 0.012, v.orig_height_m);
      if (v.height_m > target_h + 1.0e-4) {
        v.height_m = target_h;
        v.temp_k = std::max(v.temp_k, t_chip_k);
        v.chatter_ripple_um = chatter ? (4.5 * std::sin(v.x * 180.0)) : 0.4;
        cutting_now = true;
      }
    } else {
      v.temp_k = 298.0 + (v.temp_k - 298.0) * std::exp(-dt * (cfg_.coolant_on ? 1.8 : 0.45));
    }
    rem_m3 += (v.orig_height_m - v.height_m) * cell_area;
  }

  // Spawn curled hot metallic chips & incandescent titanium/steel sparks!
  if (cutting_now || chips_.size() < 24) {
    for (int k = 0; k < 4; ++k) {
      if (chips_.size() >= 48) chips_.erase(chips_.begin());
      const int sd = static_cast<int>(time_s_ * 120.0) + k * 19;
      const bool spark = ((cfg_.material_idx == 0 || cfg_.material_idx == 1) && !cfg_.coolant_on && (k % 2 == 0));
      CncChipSpark3D p{};
      p.x = tx + 0.01 * hashC(sd);
      p.y = 0.060 - cut_d * 0.5 + 0.008;
      p.z = tz + 0.01 * hashC(sd + 5);
      const double sp = spark ? 1.35 : 0.48;
      p.vx = sp * hashC(sd + 11);
      p.vy = sp * (0.55 + 0.5 * std::abs(hashC(sd + 17)));
      p.vz = sp * hashC(sd + 23);
      p.temp_k = spark ? (t_chip_k + 450.0) : t_chip_k;
      p.is_spark = spark;
      chips_.push_back(p);
    }
  }
  int n_sparks = 0;
  for (auto& c : chips_) {
    c.vy -= 4.8 * dt;
    c.x += c.vx * dt;
    c.y = std::max(0.004, c.y + c.vy * dt);
    c.z += c.vz * dt;
    if (c.is_spark) ++n_sparks;
  }

  summary_.sim_time_s = time_s_;
  summary_.tool_x_m = tx;
  summary_.tool_y_m = 0.060 - cut_d * 0.6;
  summary_.tool_z_m = tz;
  summary_.tool_tilt_rad = (cfg_.tool_kind == 0) ? (0.28 * std::sin(time_s_ * 1.9)) : 0.0;
  summary_.cutting_force_n = fc_n;
  summary_.shear_angle_deg = shear_deg;
  summary_.chip_temp_k = t_chip_k;
  summary_.roughness_ra_um = ra_um;
  summary_.removed_vol_cm3 = rem_m3 * 1.0e6;
  summary_.mrr_cm3_min = (ap_mm * 10.0 * feed) * 0.001;
  summary_.active_chips = static_cast<int>(chips_.size());
  summary_.spark_count = n_sparks;
  summary_.chatter_marks = chatter;
  return summary_;
}

std::string CncVoxelChip3DSolver::statusJson() const {
  char buf[512];
  std::snprintf(
      buf, sizeof(buf),
      "{\"cutting_force_n\":%.1f,\"shear_angle_deg\":%.1f,\"chip_temp_k\":%.1f,"
      "\"roughness_ra_um\":%.2f,\"removed_vol_cm3\":%.2f,\"mrr_cm3_min\":%.1f,"
      "\"active_chips\":%d,\"spark_count\":%d,\"chatter_marks\":%s}",
      summary_.cutting_force_n, summary_.shear_angle_deg, summary_.chip_temp_k,
      summary_.roughness_ra_um, summary_.removed_vol_cm3, summary_.mrr_cm3_min,
      summary_.active_chips, summary_.spark_count, summary_.chatter_marks ? "true" : "false");
  return buf;
}

}  // namespace ms
