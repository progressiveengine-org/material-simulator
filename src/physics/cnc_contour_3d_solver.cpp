// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/cnc_contour_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace ms {

CncToolpathPreset parseCncToolpathPreset(std::string_view preset_id) noexcept {
  if (preset_id == "gear_blank" || preset_id == "gear") {
    return CncToolpathPreset::GearBlankContour;
  }
  if (preset_id == "laser_star" || preset_id == "laser") {
    return CncToolpathPreset::LaserStarCutout;
  }
  if (preset_id == "bevel_5axis" || preset_id == "5axis") {
    return CncToolpathPreset::Tilted5AxisBevel;
  }
  return CncToolpathPreset::PocketSpiral;
}

CncContour3DSolver::CncContour3DSolver(
    const MaterialSpec& mat,
    const JohnsonCookParams& jc,
    const CncContour3DConfig& cfg)
    : mat_(mat), jc_(jc), cfg_(cfg) {
  configure(mat, jc, cfg);
}

void CncContour3DSolver::configure(
    const MaterialSpec& mat,
    const JohnsonCookParams& jc,
    const CncContour3DConfig& cfg) {
  mat_ = mat;
  jc_ = jc;
  cfg_ = cfg;
  cfg_.grid_n = std::clamp(cfg_.grid_n, 20, 64);
  cfg_.depth_of_cut_m = std::clamp(cfg_.depth_of_cut_m, 0.001, cfg_.billet_height_m * 0.72);
  cfg_.tool_radius_m = std::clamp(cfg_.tool_radius_m, 0.002, 0.015);
  cfg_.cutting_speed_m_s = std::clamp(cfg_.cutting_speed_m_s, 0.5, 14.0);
  reset();
}

void CncContour3DSolver::reset() {
  const std::size_t cells = static_cast<std::size_t>(cfg_.grid_n * cfg_.grid_n);
  heights_m_.assign(cells, cfg_.billet_height_m);
  temps_k_.assign(cells, PhysicalInvariants::kDefaultAmbientK);
  temps_next_.assign(cells, PhysicalInvariants::kDefaultAmbientK);
  sparks_.clear();
  path_u_ = 0.0;
  spindle_angle_ = 0.0;
  removed_vol_m3_ = 0.0;
  rng_state_ = 0x51a7b3u;

  double tx = 0.0, tz = 0.0, tiltx = 0.0, tiltz = 0.0;
  sampleToolpath(0.0, tx, tz, tiltx, tiltz);
  last_summary_ = CncContour3DSummary{};
  last_summary_.tool_x_m = tx;
  last_summary_.tool_y_m = cfg_.billet_height_m - cfg_.depth_of_cut_m;
  last_summary_.tool_z_m = tz;
  last_summary_.tool_tilt_x_rad = tiltx;
  last_summary_.tool_tilt_z_rad = tiltz;
  last_summary_.laser_mode = (cfg_.preset == CncToolpathPreset::LaserStarCutout);
}

void CncContour3DSolver::sampleToolpath(
    double u,
    double& ox,
    double& oz,
    double& tilt_x,
    double& tilt_z) const noexcept {
  const double uu = std::clamp(u, 0.0, 1.0);
  constexpr double kTwoPi = 2.0 * std::numbers::pi;
  const double half = 0.36 * std::min(cfg_.billet_size_x_m, cfg_.billet_size_z_m);
  tilt_x = 0.0;
  tilt_z = 0.0;

  switch (cfg_.preset) {
    case CncToolpathPreset::PocketSpiral: {
      // 3-turn inward-to-outward rounded-square pocket milling path
      const double turns = 3.0;
      const double ang = uu * turns * kTwoPi;
      const double r = half * (0.18 + 0.82 * uu);
      const double c = std::cos(ang);
      const double s = std::sin(ang);
      // Superellipse blending circle -> rounded aerospace pocket
      const double norm = std::pow(std::pow(std::abs(c), 4.0) + std::pow(std::abs(s), 4.0), 0.25);
      ox = r * (c / std::max(0.25, norm));
      oz = r * (s / std::max(0.25, norm));
      break;
    }
    case CncToolpathPreset::GearBlankContour: {
      // 12-tooth spur gear contour + central shaft bore pass
      if (uu < 0.25) {
        const double ang = (uu / 0.25) * kTwoPi;
        const double r = half * 0.28;
        ox = r * std::cos(ang);
        oz = r * std::sin(ang);
      } else {
        const double ang = ((uu - 0.25) / 0.75) * kTwoPi;
        const double tooth = 0.16 * std::sin(12.0 * ang);
        const double r = half * (0.78 + tooth);
        ox = r * std::cos(ang);
        oz = r * std::sin(ang);
      }
      break;
    }
    case CncToolpathPreset::LaserStarCutout: {
      // 5-pointed star fiber-laser kerf cutout contour
      const double ang = uu * kTwoPi;
      const double r = half * (0.64 + 0.30 * std::cos(5.0 * ang));
      ox = r * std::cos(ang);
      oz = r * std::sin(ang);
      break;
    }
    case CncToolpathPreset::Tilted5AxisBevel: {
      // Continuous figure-8 / sculpted turbine bevel with dynamic 5-axis A/B tilt (+/- 22 deg)
      const double ang = uu * kTwoPi;
      ox = half * 0.86 * std::cos(ang);
      oz = half * 0.72 * std::sin(2.0 * ang) * 0.65 + half * 0.30 * std::sin(ang);
      tilt_x = 0.38 * std::sin(ang);
      tilt_z = 0.38 * std::cos(2.0 * ang);
      break;
    }
  }
}

CncContour3DSummary CncContour3DSolver::step(double dt_s) {
  const double dt = std::clamp(dt_s, 1e-4, 0.08);
  const bool is_laser = (cfg_.preset == CncToolpathPreset::LaserStarCutout);
  const int n = cfg_.grid_n;
  const double dx = cfg_.billet_size_x_m / static_cast<double>(n);
  const double dz = cfg_.billet_size_z_m / static_cast<double>(n);
  const double cell_area = dx * dz;

  // Compute cutting force, thermal intensity, and regenerative chatter lobe ratio
  const double k_th = std::max(1.0, mat_.thermal_conductivity_w_mk);
  const double rho_cp = std::max(1e5, mat_.density_kg_m3 * mat_.specific_heat_j_kgk);
  const double alpha_th = k_th / rho_cp;
  const double ap_crit = (jc_.A_pa > 900e6) ? 0.0045 : ((jc_.A_pa > 600e6) ? 0.0055 : 0.0085);
  const double chatter_idx = is_laser ? 0.0 : (cfg_.depth_of_cut_m / ap_crit);

  const double k_shear = (jc_.A_pa * 1.12) / std::numbers::sqrt3;
  const double fc_n = is_laser
      ? 0.0
      : (k_shear * cfg_.depth_of_cut_m * 0.00014 * 2.2 * (1.0 + 0.12 * chatter_idx));
  const double cut_temp_k = is_laser
      ? std::min(jc_.T_melt_k + 120.0, jc_.T_melt_k * 1.04)
      : std::min(jc_.T_melt_k - 40.0,
                 PhysicalInvariants::kDefaultAmbientK +
                     (0.82 * k_shear * 1.75 / rho_cp) * (1.0 + 20.0 / (k_th + 12.0)));

  // Advance along contour in clean micro-samples so fast feeds never skip cells
  const double du_total = (cfg_.feed_rate_m_s * dt) / 0.52;
  const int samples = std::max(2, static_cast<int>(std::ceil(du_total / 0.004)));
  const double du = du_total / static_cast<double>(samples);

  const double eff_radius = is_laser ? (cfg_.tool_radius_m * 0.42) : cfg_.tool_radius_m;
  const double target_y = std::max(0.002, cfg_.billet_height_m - cfg_.depth_of_cut_m);

  double cur_x = 0.0, cur_z = 0.0, tilt_x = 0.0, tilt_z = 0.0;
  bool carved_any = false;

  for (int s = 0; s < samples; ++s) {
    path_u_ = std::min(1.0, path_u_ + du);
    spindle_angle_ -= (cfg_.cutting_speed_m_s / std::max(0.002, cfg_.tool_radius_m)) * (dt / static_cast<double>(samples));
    sampleToolpath(path_u_, cur_x, cur_z, tilt_x, tilt_z);

    // Subtle regenerative chatter ripple on radial offset when chatter_idx > 1.0
    const double ripple = (chatter_idx > 1.0)
        ? (0.0006 * (chatter_idx - 1.0) * std::sin(spindle_angle_ * 3.0))
        : 0.0;

    for (int iz = 0; iz < n; ++iz) {
      const double cz = -0.5 * cfg_.billet_size_z_m + (static_cast<double>(iz) + 0.5) * dz;
      const double dz_t = cz - cur_z;
      if (std::abs(dz_t) > eff_radius * 1.6) continue;
      for (int ix = 0; ix < n; ++ix) {
        const double cx = -0.5 * cfg_.billet_size_x_m + (static_cast<double>(ix) + 0.5) * dx;
        const double r = std::hypot(cx - cur_x, dz_t);
        const std::size_t id = static_cast<std::size_t>(iz * n + ix);

        if (r <= eff_radius + ripple) {
          // Bevel slope for 5-axis tilted swarf cut
          const double bevel_off = (cfg_.preset == CncToolpathPreset::Tilted5AxisBevel)
              ? ((cx - cur_x) * std::tan(tilt_z) * 0.5)
              : 0.0;
          const double floor_y = std::clamp(target_y + bevel_off, 0.002, cfg_.billet_height_m);
          if (heights_m_[id] > floor_y + 1e-6) {
            removed_vol_m3_ += (heights_m_[id] - floor_y) * cell_area;
            heights_m_[id] = floor_y;
            temps_k_[id] = std::max(temps_k_[id], cut_temp_k);
            carved_any = true;
          }
        } else if (r <= eff_radius * 1.55) {
          // Subsurface Heat-Affected Zone (HAZ) thermal rim
          const double rim_f = std::exp(-2.2 * (r - eff_radius) / eff_radius);
          temps_k_[id] = std::max(temps_k_[id], PhysicalInvariants::kDefaultAmbientK + rim_f * 0.62 * (cut_temp_k - PhysicalInvariants::kDefaultAmbientK));
        }
      }
    }
  }

  // 2D explicit Fourier heat diffusion & convective cooling across workpiece surface
  const double diff = std::clamp(alpha_th * dt / (dx * dx) * 0.35, 0.004, 0.22);
  const double cool = std::clamp(0.45 * dt, 0.002, 0.08);
  double peak_t = PhysicalInvariants::kDefaultAmbientK;
  for (int iz = 0; iz < n; ++iz) {
    for (int ix = 0; ix < n; ++ix) {
      const std::size_t id = static_cast<std::size_t>(iz * n + ix);
      const double tc = temps_k_[id];
      const double tl = temps_k_[static_cast<std::size_t>(iz * n + std::max(0, ix - 1))];
      const double tr = temps_k_[static_cast<std::size_t>(iz * n + std::min(n - 1, ix + 1))];
      const double td = temps_k_[static_cast<std::size_t>(std::max(0, iz - 1) * n + ix)];
      const double tu = temps_k_[static_cast<std::size_t>(std::min(n - 1, iz + 1) * n + ix)];
      const double tn = tc + diff * (tl + tr + td + tu - 4.0 * tc) - cool * (tc - PhysicalInvariants::kDefaultAmbientK);
      temps_next_[id] = std::max(PhysicalInvariants::kDefaultAmbientK, tn);
      peak_t = std::max(peak_t, temps_next_[id]);
    }
  }
  temps_k_.swap(temps_next_);

  // Deterministic LCG chip/spark emission from active cutting front
  auto nextRand = [&]() -> double {
    rng_state_ = rng_state_ * 1664525u + 1013904223u;
    return static_cast<double>((rng_state_ >> 8) & 0xFFFFu) / 65535.0;
  };
  if (carved_any && sparks_.size() < 120) {
    const int n_emit = is_laser ? 5 : 4;
    for (int k = 0; k < n_emit; ++k) {
      const double ang = nextRand() * 2.0 * std::numbers::pi;
      const double spd = (is_laser ? 0.45 : 0.35) + 0.45 * nextRand();
      CncSparkParticle sp{};
      sp.x = cur_x + eff_radius * 0.6 * std::cos(ang);
      sp.y = target_y + 0.002;
      sp.z = cur_z + eff_radius * 0.6 * std::sin(ang);
      sp.vx = spd * std::cos(ang);
      sp.vy = 0.25 + 0.40 * nextRand();
      sp.vz = spd * std::sin(ang);
      sp.temperature_k = cut_temp_k;
      sp.life = 1.0;
      sp.is_spark = is_laser || (cut_temp_k > 820.0 && k % 2 == 0);
      sparks_.push_back(sp);
    }
  }

  for (auto& sp : sparks_) {
    sp.vy -= 1.8 * dt;
    sp.x += sp.vx * dt;
    sp.y += sp.vy * dt;
    sp.z += sp.vz * dt;
    sp.life -= 1.6 * dt;
    sp.temperature_k = std::max(PhysicalInvariants::kDefaultAmbientK, sp.temperature_k - 320.0 * dt);
  }
  sparks_.erase(
      std::remove_if(sparks_.begin(), sparks_.end(), [](const CncSparkParticle& sp) { return sp.life <= 0.0 || sp.y < 0.0; }),
      sparks_.end());

  CncContour3DSummary out{};
  out.progress_pct = path_u_ * 100.0;
  out.tool_x_m = cur_x;
  out.tool_y_m = target_y;
  out.tool_z_m = cur_z;
  out.tool_tilt_x_rad = tilt_x;
  out.tool_tilt_z_rad = tilt_z;
  out.spindle_angle_rad = spindle_angle_;
  out.removed_volume_cm3 = removed_vol_m3_ * 1.0e6;
  out.cutting_force_n = fc_n;
  out.peak_haz_temp_k = peak_t;
  out.chatter_index = chatter_idx;
  out.active_sparks = sparks_.size();
  out.laser_mode = is_laser;
  last_summary_ = out;
  return out;
}

std::size_t CncContour3DSolver::packHeightfieldForRender(
    float* out_buf,
    std::size_t max_cells) const noexcept {
  if (out_buf == nullptr || max_cells == 0) return 0;
  const std::size_t count = std::min(max_cells, heights_m_.size());
  const double inv_h = 1.0 / std::max(1e-4, cfg_.billet_height_m);
  const double t_span = std::max(120.0, jc_.T_melt_k - PhysicalInvariants::kDefaultAmbientK);
  for (std::size_t i = 0; i < count; ++i) {
    out_buf[i * 2 + 0] = static_cast<float>(std::clamp(heights_m_[i] * inv_h, 0.0, 1.0));
    out_buf[i * 2 + 1] = static_cast<float>(std::clamp((temps_k_[i] - PhysicalInvariants::kDefaultAmbientK) / t_span, 0.0, 1.2));
  }
  return count;
}

}  // namespace ms
