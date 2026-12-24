// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/blast_euler_fsi_solver.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace ms {

namespace {

constexpr double kPAtm = 101325.0;
constexpr double kRhoAtm = 1.225;
constexpr double kMinRho = 1.0e-3;
constexpr double kMinP = 1.0e2;

inline double minmod(double a, double b) noexcept {
  if (a * b <= 0.0) return 0.0;
  return (std::abs(a) < std::abs(b)) ? a : b;
}

}  // namespace

BlastFsiPreset parseBlastFsiPreset(std::string_view preset_id) noexcept {
  if (preset_id == "mach_stem" || preset_id == "mach") return BlastFsiPreset::MachStemGroundBurst;
  if (preset_id == "sod" || preset_id == "sod_shock") return BlastFsiPreset::SodShockTube1D;
  return BlastFsiPreset::UrbanBuildingBlast;
}

BlastEulerFsiSolver::BlastEulerFsiSolver(const BlastFsiConfig& cfg) {
  configure(cfg);
}

void BlastEulerFsiSolver::configure(const BlastFsiConfig& cfg) {
  cfg_ = cfg;
  cfg_.nx = std::clamp(cfg_.nx, 24, 160);
  cfg_.ny = std::clamp(cfg_.ny, 8, 120);
  cfg_.domain_lx_m = std::max(1.0, cfg_.domain_lx_m);
  cfg_.domain_ly_m = std::max(0.5, cfg_.domain_ly_m);
  cfg_.charge_mass_tnt_kg = std::clamp(cfg_.charge_mass_tnt_kg, 0.5, 5000.0);
  cfg_.wall_strength_scale = std::clamp(cfg_.wall_strength_scale, 0.15, 6.0);
  cfg_.gamma = std::clamp(cfg_.gamma, 1.15, 1.67);
  dx_ = cfg_.domain_lx_m / static_cast<double>(cfg_.nx);
  dy_ = cfg_.domain_ly_m / static_cast<double>(cfg_.ny);
  reset();
}

BlastEulerFsiSolver::PrimVar BlastEulerFsiSolver::consToPrim(const ConsVar& c) const noexcept {
  PrimVar p{};
  p.rho = std::max(kMinRho, c.rho);
  p.u = c.rhou / p.rho;
  p.v = c.rhov / p.rho;
  const double ke = 0.5 * p.rho * (p.u * p.u + p.v * p.v);
  p.p = std::max(kMinP, (cfg_.gamma - 1.0) * (c.E - ke));
  return p;
}

BlastEulerFsiSolver::ConsVar BlastEulerFsiSolver::primToCons(const PrimVar& p) const noexcept {
  ConsVar c{};
  c.rho = std::max(kMinRho, p.rho);
  c.rhou = c.rho * p.u;
  c.rhov = c.rho * p.v;
  const double ke = 0.5 * c.rho * (p.u * p.u + p.v * p.v);
  c.E = std::max(kMinP, p.p) / (cfg_.gamma - 1.0) + ke;
  return c;
}

void BlastEulerFsiSolver::reset() {
  const std::size_t n_tot = static_cast<std::size_t>(cfg_.nx * cfg_.ny);
  cells_.assign(n_tot, primToCons({kRhoAtm, 0.0, 0.0, kPAtm}));
  next_cells_ = cells_;
  solid_.assign(n_tot, 0);
  cell_panel_id_.assign(n_tot, -1);
  panels_.clear();
  time_s_ = 0.0;
  max_reflected_pa_ = 0.0;

  if (cfg_.preset == BlastFsiPreset::SodShockTube1D) {
    // Classic 1D Sod shock tube across X: left (rho=1.0, p=1.0e5), right (rho=0.125, p=0.1e5)
    const int mid_x = cfg_.nx / 2;
    for (int iy = 0; iy < cfg_.ny; ++iy) {
      for (int ix = 0; ix < cfg_.nx; ++ix) {
        const std::size_t id = static_cast<std::size_t>(iy * cfg_.nx + ix);
        if (ix < mid_x) {
          cells_[id] = primToCons({1.0, 0.0, 0.0, 1.0e5});
        } else {
          cells_[id] = primToCons({0.125, 0.0, 0.0, 0.1e5});
        }
      }
    }
    last_summary_ = summarize(0);
    return;
  }

  // Build structural FSI target obstacles before seeding detonation fireball
  if (cfg_.preset == BlastFsiPreset::UrbanBuildingBlast) {
    // 2-story building facade with 4 deformable FSI wall panels + rigid roof slab & rear wall
    const int wall_ix0 = static_cast<int>(std::round(0.54 * cfg_.nx));
    const int wall_ix1 = std::min(cfg_.nx - 4, wall_ix0 + 2);
    const int roof_iy0 = static_cast<int>(std::round(0.62 * cfg_.ny));
    const int roof_iy1 = std::min(cfg_.ny - 2, roof_iy0 + 2);
    const int back_ix0 = std::min(cfg_.nx - 3, static_cast<int>(std::round(0.84 * cfg_.nx)));

    // 4 stacked deformable facade panels (from ground up to roof)
    const int n_panels = 4;
    for (int pid = 0; pid < n_panels; ++pid) {
      BlastFsiPanel pan;
      pan.id = pid;
      pan.ix0 = wall_ix0;
      pan.ix1 = wall_ix1;
      pan.iy0 = (pid * roof_iy0) / n_panels;
      pan.iy1 = ((pid + 1) * roof_iy0) / n_panels;
      pan.thickness_m = 0.24;
      pan.mass_per_area_kg_m2 = 380.0;
      // Middle panels carry higher bending span -> slightly lower threshold than base plinth
      const double span_fac = (pid == 1 || pid == 2) ? 0.78 : 1.05;
      pan.yield_pressure_pa = 110.0e3 * cfg_.wall_strength_scale * span_fac;
      pan.rupture_disp_m = 0.065;
      panels_.push_back(pan);

      for (int iy = pan.iy0; iy < pan.iy1; ++iy) {
        for (int ix = pan.ix0; ix < pan.ix1; ++ix) {
          const std::size_t id = static_cast<std::size_t>(iy * cfg_.nx + ix);
          solid_[id] = 1;
          cell_panel_id_[id] = pid;
        }
      }
    }

    // Rigid roof overhang and rigid rear core wall (shock diffracts over roof and enters if front breaches!)
    for (int iy = roof_iy0; iy < roof_iy1; ++iy) {
      for (int ix = wall_ix0; ix < back_ix0 + 2; ++ix) {
        solid_[static_cast<std::size_t>(iy * cfg_.nx + ix)] = 2;
      }
    }
    for (int iy = 0; iy < roof_iy0; ++iy) {
      for (int ix = back_ix0; ix < std::min(cfg_.nx, back_ix0 + 2); ++ix) {
        solid_[static_cast<std::size_t>(iy * cfg_.nx + ix)] = 2;
      }
    }
  } else if (cfg_.preset == BlastFsiPreset::MachStemGroundBurst) {
    // Elevated burst + armored blast barrier wall downstream (2 deformable FSI panels)
    const int bar_ix0 = static_cast<int>(std::round(0.66 * cfg_.nx));
    const int bar_ix1 = std::min(cfg_.nx - 3, bar_ix0 + 2);
    const int bar_h = static_cast<int>(std::round(0.45 * cfg_.ny));
    for (int pid = 0; pid < 2; ++pid) {
      BlastFsiPanel pan;
      pan.id = pid;
      pan.ix0 = bar_ix0;
      pan.ix1 = bar_ix1;
      pan.iy0 = (pid * bar_h) / 2;
      pan.iy1 = ((pid + 1) * bar_h) / 2;
      pan.thickness_m = 0.30;
      pan.mass_per_area_kg_m2 = 520.0;
      pan.yield_pressure_pa = 165.0e3 * cfg_.wall_strength_scale;
      pan.rupture_disp_m = 0.08;
      panels_.push_back(pan);
      for (int iy = pan.iy0; iy < pan.iy1; ++iy) {
        for (int ix = pan.ix0; ix < pan.ix1; ++ix) {
          const std::size_t id = static_cast<std::size_t>(iy * cfg_.nx + ix);
          solid_[id] = 1;
          cell_panel_id_[id] = pid;
        }
      }
    }
  }

  // JWL-calibrated High-Explosive TNT detonation fireball initialization:
  // Specific TNT detonation energy e_TNT = 4.184 MJ/kg distributed cleanly over a resolved core radius r_0
  const double bx = std::clamp(cfg_.burst_x_m, 1.5 * dx_, 0.48 * cfg_.domain_lx_m);
  const double by = (cfg_.preset == BlastFsiPreset::MachStemGroundBurst)
      ? std::clamp(std::max(2.4, cfg_.burst_y_m), 2.0 * dy_, 0.65 * cfg_.domain_ly_m)
      : std::clamp(cfg_.burst_y_m, 1.5 * dy_, 0.65 * cfg_.domain_ly_m);

  const double r0 = std::max(2.3 * std::max(dx_, dy_), 0.24 * std::cbrt(cfg_.charge_mass_tnt_kg));
  // Effective 2D cylindrical energy deposition scaled to preserve realistic Kinney-Graham overpressures
  const double e_tnt_j = cfg_.charge_mass_tnt_kg * 4.184e6;
  const double vol_eff = (4.0 / 3.0) * std::numbers::pi * r0 * r0 * r0;
  // Cap initial fireball pressure inside numerically crisp Mach 6-10 regime while preserving strong blast scaling
  const double p_fireball = std::clamp(
      kPAtm + (cfg_.gamma - 1.0) * (e_tnt_j / std::max(0.05, vol_eff)) * 0.22,
      8.0e5,
      4.5e7);
  const double rho_fireball = std::clamp(kRhoAtm + (cfg_.charge_mass_tnt_kg / std::max(0.05, vol_eff)) * 0.35, 2.5, 45.0);

  for (int iy = 0; iy < cfg_.ny; ++iy) {
    const double y = (static_cast<double>(iy) + 0.5) * dy_;
    for (int ix = 0; ix < cfg_.nx; ++ix) {
      const std::size_t id = static_cast<std::size_t>(iy * cfg_.nx + ix);
      if (solid_[id] != 0) continue;
      const double x = (static_cast<double>(ix) + 0.5) * dx_;
      const double r = std::hypot(x - bx, y - by);
      if (r <= r0 * 1.45) {
        const double w = std::exp(-2.2 * (r / r0) * (r / r0));
        const double p_init = kPAtm + (p_fireball - kPAtm) * w;
        const double rho_init = kRhoAtm + (rho_fireball - kRhoAtm) * w;
        cells_[id] = primToCons({rho_init, 0.0, 0.0, p_init});
      }
    }
  }
  last_summary_ = summarize(0);
}

std::array<double, 4> BlastEulerFsiSolver::hllcFluxX(const PrimVar& L, const PrimVar& R) const noexcept {
  const double g = cfg_.gamma;
  const double aL = std::sqrt(g * L.p / L.rho);
  const double aR = std::sqrt(g * R.p / R.rho);

  // Roe-averaged wave speed estimates (Batten et al. 1997)
  const double sqL = std::sqrt(L.rho);
  const double sqR = std::sqrt(R.rho);
  const double inv_sq = 1.0 / (sqL + sqR);
  const double u_roe = (sqL * L.u + sqR * R.u) * inv_sq;
  const double v_roe = (sqL * L.v + sqR * R.v) * inv_sq;
  const double HL = (L.p / (g - 1.0) + 0.5 * L.rho * (L.u * L.u + L.v * L.v) + L.p) / L.rho;
  const double HR = (R.p / (g - 1.0) + 0.5 * R.rho * (R.u * R.u + R.v * R.v) + R.p) / R.rho;
  const double H_roe = (sqL * HL + sqR * HR) * inv_sq;
  const double a_roe = std::sqrt(std::max(1.0, (g - 1.0) * (H_roe - 0.5 * (u_roe * u_roe + v_roe * v_roe))));

  const double SL = std::min(L.u - aL, u_roe - a_roe);
  const double SR = std::max(R.u + aR, u_roe + a_roe);

  const ConsVar UL = primToCons(L);
  const ConsVar UR = primToCons(R);
  const std::array<double, 4> FL = {
      L.rho * L.u,
      L.rho * L.u * L.u + L.p,
      L.rho * L.u * L.v,
      L.u * (UL.E + L.p),
  };
  const std::array<double, 4> FR = {
      R.rho * R.u,
      R.rho * R.u * R.u + R.p,
      R.rho * R.u * R.v,
      R.u * (UR.E + R.p),
  };

  if (SL >= 0.0) return FL;
  if (SR <= 0.0) return FR;

  const double num = R.p - L.p + L.rho * L.u * (SL - L.u) - R.rho * R.u * (SR - R.u);
  const double den = L.rho * (SL - L.u) - R.rho * (SR - R.u);
  const double S_star = (std::abs(den) > 1e-12) ? (num / den) : 0.5 * (L.u + R.u);

  if (S_star >= 0.0) {
    const double fac = L.rho * (SL - L.u) / (SL - S_star + ((std::abs(SL - S_star) < 1e-12) ? 1e-12 : 0.0));
    const double e_star = (UL.E / L.rho) + (S_star - L.u) * (S_star + L.p / (L.rho * (SL - L.u)));
    const std::array<double, 4> Ustar = {fac, fac * S_star, fac * L.v, fac * e_star};
    return {
        FL[0] + SL * (Ustar[0] - UL.rho),
        FL[1] + SL * (Ustar[1] - UL.rhou),
        FL[2] + SL * (Ustar[2] - UL.rhov),
        FL[3] + SL * (Ustar[3] - UL.E),
    };
  }
  const double fac = R.rho * (SR - R.u) / (SR - S_star + ((std::abs(SR - S_star) < 1e-12) ? 1e-12 : 0.0));
  const double e_star = (UR.E / R.rho) + (S_star - R.u) * (S_star + R.p / (R.rho * (SR - R.u)));
  const std::array<double, 4> Ustar = {fac, fac * S_star, fac * R.v, fac * e_star};
  return {
      FR[0] + SR * (Ustar[0] - UR.rho),
      FR[1] + SR * (Ustar[1] - UR.rhou),
      FR[2] + SR * (Ustar[2] - UR.rhov),
      FR[3] + SR * (Ustar[3] - UR.E),
  };
}

std::array<double, 4> BlastEulerFsiSolver::hllcFluxY(const PrimVar& B, const PrimVar& T) const noexcept {
  // Rotate (u, v) -> (v, -u), call hllcFluxX, rotate momentum fluxes back
  const PrimVar L{B.rho, B.v, -B.u, B.p};
  const PrimVar R{T.rho, T.v, -T.u, T.p};
  const auto fx = hllcFluxX(L, R);
  return {fx[0], -fx[2], fx[1], fx[3]};
}

double BlastEulerFsiSolver::computeStableDt() const noexcept {
  double max_wave_x = 340.0;
  double max_wave_y = 340.0;
  for (std::size_t i = 0; i < cells_.size(); ++i) {
    if (solid_[i] != 0) continue;
    const PrimVar p = consToPrim(cells_[i]);
    const double a = std::sqrt(cfg_.gamma * p.p / p.rho);
    max_wave_x = std::max(max_wave_x, std::abs(p.u) + a);
    max_wave_y = std::max(max_wave_y, std::abs(p.v) + a);
  }
  const double cfl = 0.40;
  const double dt_cfl = cfl / (max_wave_x / dx_ + max_wave_y / dy_);
  return std::clamp(dt_cfl, 1.0e-7, 2.0e-4);
}

void BlastEulerFsiSolver::stepSingle(double dt) {
  const int nx = cfg_.nx;
  const int ny = cfg_.ny;
  const std::size_t n_tot = cells_.size();

  // Precompute primitive states for MUSCL slope reconstruction
  std::vector<PrimVar> prim(n_tot);
  for (std::size_t i = 0; i < n_tot; ++i) {
    prim[i] = consToPrim(cells_[i]);
  }
  next_cells_ = cells_;

  const double dtdx = dt / dx_;
  const double dtdy = dt / dy_;

  auto idx = [nx](int ix, int iy) -> std::size_t {
    return static_cast<std::size_t>(iy * nx + ix);
  };

  // Helper to fetch fluid primitive with reflective ghost across solid walls
  auto fetchX = [&](int ix, int iy, const PrimVar& fallback) -> PrimVar {
    if (ix < 0 || ix >= nx) return fallback;  // Transmissive outer X boundary
    const std::size_t id = idx(ix, iy);
    if (solid_[id] != 0) {
      PrimVar ref = fallback;
      ref.u = -ref.u;
      return ref;
    }
    return prim[id];
  };

  auto fetchY = [&](int ix, int iy, const PrimVar& fallback) -> PrimVar {
    if (iy < 0) {
      // Reflective rigid ground at y = 0 (creates true Mach Stem reflection!)
      PrimVar gnd = fallback;
      if (cfg_.preset != BlastFsiPreset::SodShockTube1D) gnd.v = -gnd.v;
      return gnd;
    }
    if (iy >= ny) return fallback;  // Transmissive open sky top boundary
    const std::size_t id = idx(ix, iy);
    if (solid_[id] != 0) {
      PrimVar ref = fallback;
      ref.v = -ref.v;
      return ref;
    }
    return prim[id];
  };

  // 1. X-direction MUSCL-Minmod + HLLC flux sweep
  for (int iy = 0; iy < ny; ++iy) {
    for (int ix = 0; ix <= nx; ++ix) {
      const bool hasL = (ix > 0 && solid_[idx(ix - 1, iy)] == 0);
      const bool hasR = (ix < nx && solid_[idx(ix, iy)] == 0);
      if (!hasL && !hasR) continue;

      PrimVar L{};
      PrimVar R{};
      if (hasL && hasR) {
        const PrimVar cL = prim[idx(ix - 1, iy)];
        const PrimVar cR = prim[idx(ix, iy)];
        const PrimVar cLL = fetchX(ix - 2, iy, cL);
        const PrimVar cRR = fetchX(ix + 1, iy, cR);

        L.rho = std::max(kMinRho, cL.rho + 0.5 * minmod(cL.rho - cLL.rho, cR.rho - cL.rho));
        L.u = cL.u + 0.5 * minmod(cL.u - cLL.u, cR.u - cL.u);
        L.v = cL.v + 0.5 * minmod(cL.v - cLL.v, cR.v - cL.v);
        L.p = std::max(kMinP, cL.p + 0.5 * minmod(cL.p - cLL.p, cR.p - cL.p));

        R.rho = std::max(kMinRho, cR.rho - 0.5 * minmod(cR.rho - cL.rho, cRR.rho - cR.rho));
        R.u = cR.u - 0.5 * minmod(cR.u - cL.u, cRR.u - cR.u);
        R.v = cR.v - 0.5 * minmod(cR.v - cL.v, cRR.v - cR.v);
        R.p = std::max(kMinP, cR.p - 0.5 * minmod(cR.p - cL.p, cRR.p - cR.p));
      } else if (hasL) {
        L = prim[idx(ix - 1, iy)];
        R = L;
        if (ix < nx) R.u = -L.u;  // Reflective wall face on right (if outer boundary, transmissive)
      } else {
        R = prim[idx(ix, iy)];
        L = R;
        if (ix > 0) L.u = -R.u;   // Reflective wall face on left
      }

      const auto F = hllcFluxX(L, R);
      if (hasL) {
        auto& uL = next_cells_[idx(ix - 1, iy)];
        uL.rho -= dtdx * F[0];
        uL.rhou -= dtdx * F[1];
        uL.rhov -= dtdx * F[2];
        uL.E -= dtdx * F[3];
      }
      if (hasR) {
        auto& uR = next_cells_[idx(ix, iy)];
        uR.rho += dtdx * F[0];
        uR.rhou += dtdx * F[1];
        uR.rhov += dtdx * F[2];
        uR.E += dtdx * F[3];
      }
    }
  }

  // 2. Y-direction MUSCL-Minmod + HLLC flux sweep
  for (int ix = 0; ix < nx; ++ix) {
    for (int iy = 0; iy <= ny; ++iy) {
      const bool hasB = (iy > 0 && solid_[idx(ix, iy - 1)] == 0);
      const bool hasT = (iy < ny && solid_[idx(ix, iy)] == 0);
      if (!hasB && !hasT) continue;

      PrimVar B{};
      PrimVar T{};
      if (hasB && hasT) {
        const PrimVar cB = prim[idx(ix, iy - 1)];
        const PrimVar cT = prim[idx(ix, iy)];
        const PrimVar cBB = fetchY(ix, iy - 2, cB);
        const PrimVar cTT = fetchY(ix, iy + 1, cT);

        B.rho = std::max(kMinRho, cB.rho + 0.5 * minmod(cB.rho - cBB.rho, cT.rho - cB.rho));
        B.u = cB.u + 0.5 * minmod(cB.u - cBB.u, cT.u - cB.u);
        B.v = cB.v + 0.5 * minmod(cB.v - cBB.v, cT.v - cB.v);
        B.p = std::max(kMinP, cB.p + 0.5 * minmod(cB.p - cBB.p, cT.p - cB.p));

        T.rho = std::max(kMinRho, cT.rho - 0.5 * minmod(cT.rho - cB.rho, cTT.rho - cT.rho));
        T.u = cT.u - 0.5 * minmod(cT.u - cB.u, cTT.u - cT.u);
        T.v = cT.v - 0.5 * minmod(cT.v - cB.v, cTT.v - cT.v);
        T.p = std::max(kMinP, cT.p - 0.5 * minmod(cT.p - cB.p, cTT.p - cT.p));
      } else if (hasB) {
        B = prim[idx(ix, iy - 1)];
        T = B;
        if (iy < ny) T.v = -B.v;  // Solid ceiling / obstacle underside
      } else {
        T = prim[idx(ix, iy)];
        B = T;
        if (iy > 0 || cfg_.preset != BlastFsiPreset::SodShockTube1D) {
          B.v = -T.v;             // Reflective ground y = 0 or solid top face
        }
      }

      const auto G = hllcFluxY(B, T);
      if (hasB) {
        auto& uB = next_cells_[idx(ix, iy - 1)];
        uB.rho -= dtdy * G[0];
        uB.rhou -= dtdy * G[1];
        uB.rhov -= dtdy * G[2];
        uB.E -= dtdy * G[3];
      }
      if (hasT) {
        auto& uT = next_cells_[idx(ix, iy)];
        uT.rho += dtdy * G[0];
        uT.rhou += dtdy * G[1];
        uT.rhov += dtdy * G[2];
        uT.E += dtdy * G[3];
      }
    }
  }

  // Positivity-preserving clamp on density & internal energy
  for (std::size_t i = 0; i < n_tot; ++i) {
    if (solid_[i] != 0) continue;
    auto& c = next_cells_[i];
    if (!std::isfinite(c.rho) || !std::isfinite(c.E)) {
      c = primToCons({kRhoAtm, 0.0, 0.0, kPAtm});
      continue;
    }
    c.rho = std::max(kMinRho, c.rho);
    const double ke = 0.5 * (c.rhou * c.rhou + c.rhov * c.rhov) / c.rho;
    const double e_min = kMinP / (cfg_.gamma - 1.0);
    if (c.E - ke < e_min) c.E = ke + e_min;
  }

  cells_.swap(next_cells_);
  updateFsiPanels(dt);
  time_s_ += dt;
}

void BlastEulerFsiSolver::updateFsiPanels(double dt) {
  for (auto& pan : panels_) {
    if (pan.breached) continue;
    double p_front_sum = 0.0;
    double p_back_sum = 0.0;
    int count = 0;
    for (int iy = pan.iy0; iy < pan.iy1; ++iy) {
      if (pan.ix0 > 0) {
        p_front_sum += cellPressurePa(pan.ix0 - 1, iy);
      } else {
        p_front_sum += kPAtm;
      }
      if (pan.ix1 < cfg_.nx) {
        p_back_sum += cellPressurePa(pan.ix1, iy);
      } else {
        p_back_sum += kPAtm;
      }
      ++count;
    }
    if (count <= 0) continue;
    const double p_front = p_front_sum / static_cast<double>(count);
    const double p_back = p_back_sum / static_cast<double>(count);
    const double over_p = std::max(0.0, p_front - kPAtm);
    const double net_p = p_front - p_back;

    pan.peak_pressure_pa = std::max(pan.peak_pressure_pa, over_p);
    max_reflected_pa_ = std::max(max_reflected_pa_, over_p);
    if (over_p > 500.0) {
      pan.impulse_pa_s += over_p * dt;
    }

    // Nonlinear SDOF structural panel resistance (elastic-plastic flexural resistance + damping)
    const double omega_n = 2.0 * std::numbers::pi * 38.0;  // ~38 Hz masonry/RC wall fundamental mode
    const double k_eff = pan.mass_per_area_kg_m2 * omega_n * omega_n;
    const double c_damp = 0.08 * 2.0 * pan.mass_per_area_kg_m2 * omega_n;
    const double r_el = std::min(pan.yield_pressure_pa, k_eff * std::abs(pan.displacement_m));
    const double r_sign = (pan.displacement_m >= 0.0) ? 1.0 : -1.0;
    const double accel = (net_p - r_sign * r_el * (1.0 - 0.7 * pan.damage) - c_damp * pan.velocity_m_s)
                       / std::max(20.0, pan.mass_per_area_kg_m2);

    pan.velocity_m_s += accel * dt;
    pan.displacement_m += pan.velocity_m_s * dt;
    if (pan.displacement_m < 0.0) {
      pan.displacement_m *= 0.5;
      pan.velocity_m_s *= 0.5;
    }

    // Irreversible flexural + overpressure damage accumulation
    const double disp_dmg = std::abs(pan.displacement_m) / std::max(0.01, pan.rupture_disp_m);
    const double stress_dmg = (over_p > pan.yield_pressure_pa)
        ? 0.45 * ((over_p - pan.yield_pressure_pa) / std::max(1.0e4, pan.yield_pressure_pa))
        : 0.0;
    pan.damage = std::clamp(std::max(pan.damage, std::max(disp_dmg, stress_dmg)), 0.0, 1.0);

    // TWO-WAY FSI BREACH: when panel ruptures, open its solid cells into the gas flow!
    if (pan.damage >= 0.999) {
      pan.breached = true;
      for (int iy = pan.iy0; iy < pan.iy1; ++iy) {
        const PrimVar front_state = (pan.ix0 > 0)
            ? consToPrim(cells_[static_cast<std::size_t>(iy * cfg_.nx + (pan.ix0 - 1))])
            : PrimVar{kRhoAtm, 0.0, 0.0, kPAtm};
        const PrimVar back_state = (pan.ix1 < cfg_.nx)
            ? consToPrim(cells_[static_cast<std::size_t>(iy * cfg_.nx + pan.ix1)])
            : PrimVar{kRhoAtm, 0.0, 0.0, kPAtm};
        const PrimVar mix{
            0.5 * (front_state.rho + back_state.rho),
            0.5 * (front_state.u + pan.velocity_m_s),
            0.5 * (front_state.v + back_state.v),
            0.5 * (front_state.p + back_state.p),
        };
        for (int ix = pan.ix0; ix < pan.ix1; ++ix) {
          const std::size_t id = static_cast<std::size_t>(iy * cfg_.nx + ix);
          solid_[id] = 0;
          cells_[id] = primToCons(mix);
        }
      }
    }
  }
}

BlastFsiSummary BlastEulerFsiSolver::step(double dt_s) {
  const double target = std::max(1.0e-6, dt_s);
  double rem = target;
  int steps = 0;
  const int max_steps = (cfg_.mode == SimulationMode::HighPrecision) ? 400 : 120;
  while (rem > 1.0e-9 && steps < max_steps) {
    const double dt = std::min(rem, computeStableDt());
    stepSingle(dt);
    rem -= dt;
    ++steps;
  }
  last_summary_ = summarize(steps);
  return last_summary_;
}

BlastFsiSummary BlastEulerFsiSolver::summarize(int steps) const noexcept {
  BlastFsiSummary s{};
  s.time_ms = time_s_ * 1000.0;
  s.steps_executed = steps;
  s.total_panels = panels_.size();
  s.max_reflected_kpa = max_reflected_pa_ * 1e-3;

  for (std::size_t i = 0; i < cells_.size(); ++i) {
    if (solid_[i] != 0) continue;
    const PrimVar p = consToPrim(cells_[i]);
    const double over_kpa = (p.p - kPAtm) * 1e-3;
    const double a = std::sqrt(cfg_.gamma * p.p / p.rho);
    const double mach = std::hypot(p.u, p.v) / std::max(1.0, a);
    s.peak_overpressure_kpa = std::max(s.peak_overpressure_kpa, over_kpa);
    s.max_mach_number = std::max(s.max_mach_number, mach);
  }
  for (const auto& pan : panels_) {
    s.max_panel_disp_mm = std::max(s.max_panel_disp_mm, std::abs(pan.displacement_m) * 1000.0);
    s.peak_impulse_kpa_ms = std::max(s.peak_impulse_kpa_ms, pan.impulse_pa_s);  // 1 Pa*s == 1 kPa*ms!
    if (pan.breached) ++s.breached_panels;
  }
  return s;
}

double BlastEulerFsiSolver::cellPressurePa(int ix, int iy) const noexcept {
  if (ix < 0 || ix >= cfg_.nx || iy < 0 || iy >= cfg_.ny) return kPAtm;
  const std::size_t id = static_cast<std::size_t>(iy * cfg_.nx + ix);
  if (solid_[id] != 0) return kPAtm;
  return consToPrim(cells_[id]).p;
}

double BlastEulerFsiSolver::cellDensity(int ix, int iy) const noexcept {
  if (ix < 0 || ix >= cfg_.nx || iy < 0 || iy >= cfg_.ny) return kRhoAtm;
  const std::size_t id = static_cast<std::size_t>(iy * cfg_.nx + ix);
  return consToPrim(cells_[id]).rho;
}

double BlastEulerFsiSolver::cellVelocityX(int ix, int iy) const noexcept {
  if (ix < 0 || ix >= cfg_.nx || iy < 0 || iy >= cfg_.ny) return 0.0;
  const std::size_t id = static_cast<std::size_t>(iy * cfg_.nx + ix);
  if (solid_[id] != 0) return 0.0;
  return consToPrim(cells_[id]).u;
}

double BlastEulerFsiSolver::cellVelocityY(int ix, int iy) const noexcept {
  if (ix < 0 || ix >= cfg_.nx || iy < 0 || iy >= cfg_.ny) return 0.0;
  const std::size_t id = static_cast<std::size_t>(iy * cfg_.nx + ix);
  if (solid_[id] != 0) return 0.0;
  return consToPrim(cells_[id]).v;
}

bool BlastEulerFsiSolver::isSolidCell(int ix, int iy) const noexcept {
  if (ix < 0 || ix >= cfg_.nx || iy < 0 || iy >= cfg_.ny) return false;
  return solid_[static_cast<std::size_t>(iy * cfg_.nx + ix)] != 0;
}

std::size_t BlastEulerFsiSolver::packFieldForRender(float* out_buf, std::size_t max_cells) const noexcept {
  if (out_buf == nullptr || max_cells == 0) return 0;
  const std::size_t count = std::min(max_cells, cells_.size());
  for (std::size_t i = 0; i < count; ++i) {
    const std::size_t o = i * 3;
    if (solid_[i] != 0) {
      const int pid = cell_panel_id_[i];
      const float dmg = (pid >= 0 && static_cast<std::size_t>(pid) < panels_.size())
          ? static_cast<float>(panels_[static_cast<std::size_t>(pid)].damage)
          : 0.0f;
      out_buf[o + 0] = 0.0f;
      out_buf[o + 1] = dmg;
      out_buf[o + 2] = static_cast<float>(solid_[i]);
    } else {
      const PrimVar p = consToPrim(cells_[i]);
      out_buf[o + 0] = static_cast<float>((p.p - kPAtm) * 1e-3);
      out_buf[o + 1] = static_cast<float>(std::hypot(p.u, p.v));
      out_buf[o + 2] = 0.0f;
    }
  }
  return count;
}

}  // namespace ms
