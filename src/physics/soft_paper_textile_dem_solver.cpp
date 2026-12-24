// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/soft_paper_textile_dem_solver.h"

#include <algorithm>
#include <cmath>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;

double clampVal(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));
}

double hashVal(int s) {
  const double v = std::sin(static_cast<double>(s) * 23.17 + 17.3) * 43758.5453;
  return (v - std::floor(v)) * 2.0 - 1.0;
}
}  // namespace

SoftMatterDemMode parseSoftMatterDemMode(std::string_view name) noexcept {
  if (name == "paper_origami_wet" || name == "paper") return SoftMatterDemMode::PaperOrigamiWetting;
  if (name == "granular_dem_3d" || name == "dem" || name == "sand") return SoftMatterDemMode::GranularDem3D;
  return SoftMatterDemMode::KevlarBallisticWeave;
}

SoftPaperTextileDemSolver::SoftPaperTextileDemSolver(const SoftMatterDemConfig& cfg) : cfg_(cfg) {
  reset();
}

void SoftPaperTextileDemSolver::configure(const SoftMatterDemConfig& cfg) {
  cfg_ = cfg;
  reset();
}

void SoftPaperTextileDemSolver::reset() {
  time_s_ = 0.0;
  summary_ = {};
  pts_.clear();

  if (cfg_.mode == SoftMatterDemMode::GranularDem3D) {
    // 144 3D granular sand/gravel spheres dropped into retaining-wall bin
    for (int iy = 0; iy < 6; ++iy) {
      for (int iz = 0; iz < 4; ++iz) {
        for (int ix = 0; ix < 6; ++ix) {
          SoftDemParticle3D p{};
          const int id = ix + 6 * (iz + 4 * iy);
          p.x = -0.22 + static_cast<double>(ix) * 0.042 + 0.004 * hashVal(id);
          p.y = 0.05 + static_cast<double>(iy) * 0.040;
          p.z = (static_cast<double>(iz) - 1.5) * 0.042 + 0.004 * hashVal(id + 99);
          p.r = 0.019;
          p.kind = 0;
          pts_.push_back(p);
        }
      }
    }
  }
  (void)step(0.02);
}

SoftMatterDemSummary SoftPaperTextileDemSolver::step(double dt_s) {
  const double dt = clampVal(dt_s, 0.004, 0.04);
  time_s_ += dt;

  if (cfg_.mode == SoftMatterDemMode::PaperOrigamiWetting) {
    // Cellulose hydrogen-bond network: dry MD tensile ~ 48 MPa; wet saturated drops to ~4.8 MPa (10x reduction!)
    const double sat = clampVal(cfg_.moisture_or_vel * 0.01, 0.0, 1.0);
    const double wet_front_r = clampVal(0.04 + 0.24 * sat * std::min(1.0, time_s_ * 0.65 + 0.45), 0.01, 0.30);
    const double dry_mpa = 48.0;
    const double wet_mpa = dry_mpa * (0.10 + 0.90 * std::exp(-3.4 * sat));
    const double crease_deg = clampVal(18.0 + cfg_.tension_or_mu * 95.0, 0.0, 145.0);
    const bool torn = (cfg_.tension_or_mu * 18.0 > wet_mpa);

    pts_.clear();
    int wet_cnt = 0;
    for (int iz = 0; iz < 8; ++iz) {
      for (int ix = 0; ix < 10; ++ix) {
        const double u = (static_cast<double>(ix) - 4.5) * 0.045;
        const double w = (static_cast<double>(iz) - 3.5) * 0.045;
        const double dist = std::hypot(u, w);
        const double moist = clampVal(1.0 - (dist / std::max(0.02, wet_front_r)), 0.0, 1.0) * sat;
        if (moist > 0.15) ++wet_cnt;
        // Origami V-crease folding along x = 0 + wet sag + central tear separation!
        const double fold_y = std::abs(u) * std::sin(crease_deg * 0.5 * kPi / 180.0) - moist * 0.045;
        const double tear_dx = (torn && std::abs(w) < 0.08) ? ((u >= 0 ? 1.0 : -1.0) * 0.04) : 0.0;
        pts_.push_back({u + tear_dx, fold_y, w, 0, 0, 0, 0.021, moist, torn && std::abs(u) < 0.04, 0});
      }
    }
    summary_.sim_time_s = time_s_;
    summary_.wet_tensile_mpa = wet_mpa;
    summary_.crease_angle_deg = crease_deg;
    summary_.wetted_area_pct = (static_cast<double>(wet_cnt) / 80.0) * 100.0;
    summary_.snapped_yarns = torn ? 12 : 0;
  } else if (cfg_.mode == SoftMatterDemMode::KevlarBallisticWeave) {
    // 9x9 yarn-level Kevlar 29 (E=70 GPa, sigma_u=2900 MPa) weave under 9mm/.357 bullet impact!
    const double v_imp = clampVal(cfg_.moisture_or_vel, 120.0, 950.0);
    const double plies = clampVal(cfg_.tension_or_mu * 24.0, 4.0, 36.0);
    // Cunniff dimensionless ballistic limit V50 for aramid weave
    const double v50 = 165.0 * std::sqrt(plies / 4.0);
    const bool stopped = (v_imp <= v50);
    const double prog = clampVal(std::fmod(time_s_, 2.0) / 0.65, 0.05, 1.0);
    const double bfs_mm = clampVal((v_imp / std::max(100.0, v50)) * 34.0 * prog, 2.0, 75.0);
    int snapped = 0;

    pts_.clear();
    for (int iy = 0; iy < 9; ++iy) {
      for (int ix = 0; ix < 9; ++ix) {
        const double x = (static_cast<double>(ix) - 4.0) * 0.038;
        const double y = (static_cast<double>(iy) - 4.0) * 0.038;
        const double r = std::hypot(x, y);
        // Transverse pyramidal cone wave propagating outward from impact center!
        const double cone = std::max(0.0, 1.0 - r / (0.19 * prog + 0.04));
        const double dz = (bfs_mm * 0.0028) * cone;
        const bool brk = (!stopped && r < 0.065 * prog);
        if (brk) ++snapped;
        pts_.push_back({x, y, dz, 0, 0, 0, 0.017, cone, brk, 0});
      }
    }
    // Bullet nose interacting with central weave!
    const double bz = stopped ? (bfs_mm * 0.0028 - 0.025) : (bfs_mm * 0.0038 + 0.08 * prog);
    pts_.push_back({0.0, 0.0, bz, 0, 0, 0, 0.024, 1.0, false, 1});

    summary_.sim_time_s = time_s_;
    summary_.back_face_deflect_mm = bfs_mm;
    summary_.snapped_yarns = snapped;
    summary_.bullet_stopped = stopped;
  } else {
    // 3D Granular DEM (Hertz-Mindlin normal repulsion + Coulomb friction + wet capillary cohesion!)
    const double mu = clampVal(cfg_.tension_or_mu, 0.15, 1.15);
    const double wet_pct = clampVal(cfg_.moisture_or_vel * 0.15, 0.0, 30.0);
    const double coh_kpa = 2.8 * std::sin(clampVal(wet_pct / 20.0, 0.0, 1.0) * kPi * 0.65);
    const double phi_deg = clampVal(std::atan(mu) * 180.0 / kPi + coh_kpa * 2.2, 16.0, 54.0);
    const double k_a = std::pow(std::tan((45.0 - 0.5 * phi_deg) * kPi / 180.0), 2.0);
    const double wall_p_kpa = std::max(0.2, k_a * 16.5 * 2.5 - 2.0 * coh_kpa * std::sqrt(k_a));

    const int n = static_cast<int>(pts_.size());
    for (int i = 0; i < n; ++i) {
      auto& p = pts_[static_cast<std::size_t>(i)];
      p.vy -= 9.81 * dt;
      // Pairwise Hertzian spring-dashpot contact repulsion + wet capillary attraction
      for (int j = i + 1; j < n; ++j) {
        auto& q = pts_[static_cast<std::size_t>(j)];
        const double dx = q.x - p.x, dy = q.y - p.y, dz = q.z - p.z;
        const double d2 = dx * dx + dy * dy + dz * dz;
        const double rsum = p.r + q.r;
        if (d2 < rsum * rsum && d2 > 1.0e-8) {
          const double d = std::sqrt(d2);
          const double ov = rsum - d;
          const double nx = dx / d, ny = dy / d, nz = dz / d;
          const double fn = 420.0 * ov - coh_kpa * 0.04;
          p.vx -= fn * nx * dt; p.vy -= fn * ny * dt; p.vz -= fn * nz * dt;
          q.vx += fn * nx * dt; q.vy += fn * ny * dt; q.vz += fn * nz * dt;
          // Friction damping
          const double damp = clampVal(1.0 - mu * 0.18, 0.72, 0.96);
          p.vx *= damp; p.vz *= damp; q.vx *= damp; q.vz *= damp;
          p.stress_or_wet = std::max(p.stress_or_wet, ov * 40.0);
        }
      }
      p.x += p.vx * dt; p.y += p.vy * dt; p.z += p.vz * dt;
      if (p.y < p.r) { p.y = p.r; p.vy = -0.15 * p.vy; p.vx *= (1.0 - 0.35 * mu); p.vz *= (1.0 - 0.35 * mu); }
      if (p.x < -0.26) { p.x = -0.26; p.vx = std::abs(p.vx) * 0.2; }
      if (p.x > 0.28) { p.x = 0.28; p.vx = -std::abs(p.vx) * 0.2; }
      p.z = clampVal(p.z, -0.10, 0.10);
    }

    summary_.sim_time_s = time_s_;
    summary_.grain_count = n;
    summary_.angle_of_repose_deg = phi_deg;
    summary_.wall_pressure_kpa = wall_p_kpa;
  }
  return summary_;
}

}  // namespace ms
