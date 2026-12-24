// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/blast_3d_combustion_solver.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace ms {

namespace {

constexpr double kPAmb = 101325.0;
constexpr double kRhoAmb = 1.225;
constexpr double kRGas = 287.05;  // J/(kg*K) for dry air

struct Cons5 {
  double rho, m1, m2, m3, E;
};

struct Prim5 {
  double rho, u1, u2, u3, p;
};

inline double minmod(double a, double b) noexcept {
  if (a * b <= 0.0) return 0.0;
  return (std::abs(a) < std::abs(b)) ? a : b;
}

inline Prim5 toPrim(const Cons5& c, double gamma) noexcept {
  const double rho = std::max(0.05, c.rho);
  const double u1 = c.m1 / rho;
  const double u2 = c.m2 / rho;
  const double u3 = c.m3 / rho;
  const double ke = 0.5 * rho * (u1 * u1 + u2 * u2 + u3 * u3);
  const double p = std::max(5000.0, (gamma - 1.0) * (c.E - ke));
  return {rho, u1, u2, u3, p};
}

inline Cons5 toCons(const Prim5& w, double gamma) noexcept {
  const double ke = 0.5 * w.rho * (w.u1 * w.u1 + w.u2 * w.u2 + w.u3 * w.u3);
  return {w.rho, w.rho * w.u1, w.rho * w.u2, w.rho * w.u3, w.p / (gamma - 1.0) + ke};
}

inline Cons5 eulerFlux1D(const Prim5& w, double gamma) noexcept {
  const double ke = 0.5 * w.rho * (w.u1 * w.u1 + w.u2 * w.u2 + w.u3 * w.u3);
  const double E = w.p / (gamma - 1.0) + ke;
  return {
      w.rho * w.u1,
      w.rho * w.u1 * w.u1 + w.p,
      w.rho * w.u1 * w.u2,
      w.rho * w.u1 * w.u3,
      w.u1 * (E + w.p),
  };
}

inline double signedSafeDenom(double v) noexcept {
  if (std::abs(v) < 1e-9) return (v < 0.0) ? -1e-9 : 1e-9;
  return v;
}

// Toro HLLC 3D Riemann flux along the active sweep axis (exact signed wave denominators)
inline Cons5 hllcFlux(const Prim5& L, const Prim5& R, double gamma) noexcept {
  const double aL = std::sqrt(gamma * L.p / std::max(0.05, L.rho));
  const double aR = std::sqrt(gamma * R.p / std::max(0.05, R.rho));
  const double SL = std::min(L.u1 - aL, R.u1 - aR);
  const double SR = std::max(L.u1 + aL, R.u1 + aR);

  if (SL >= 0.0) return eulerFlux1D(L, gamma);
  if (SR <= 0.0) return eulerFlux1D(R, gamma);

  const double num = R.p - L.p + L.rho * L.u1 * (SL - L.u1) - R.rho * R.u1 * (SR - R.u1);
  const double den = signedSafeDenom(L.rho * (SL - L.u1) - R.rho * (SR - R.u1));
  const double Sstar = num / den;

  auto starFlux = [&](const Prim5& W, double S) -> Cons5 {
    const Cons5 U = toCons(W, gamma);
    const Cons5 F = eulerFlux1D(W, gamma);
    const double rhoSmU = signedSafeDenom(W.rho * (S - W.u1));
    const double fac = W.rho * (S - W.u1) / signedSafeDenom(S - Sstar);
    const double eStar = U.E / W.rho + (Sstar - W.u1) * (Sstar + W.p / rhoSmU);
    const Cons5 Ustar{
        fac,
        fac * Sstar,
        fac * W.u2,
        fac * W.u3,
        fac * eStar,
    };
    return {
        F.rho + S * (Ustar.rho - U.rho),
        F.m1 + S * (Ustar.m1 - U.m1),
        F.m2 + S * (Ustar.m2 - U.m2),
        F.m3 + S * (Ustar.m3 - U.m3),
        F.E + S * (Ustar.E - U.E),
    };
  };

  return (Sstar >= 0.0) ? starFlux(L, SL) : starFlux(R, SR);
}

}  // namespace

Blast3DPreset parseBlast3DPreset(std::string_view name) noexcept {
  if (name == "thermobaric" || name == "combustion" || name == "oxidation") {
    return Blast3DPreset::ThermobaricCombustion;
  }
  if (name == "open_air" || name == "spherical" || name == "sedov") {
    return Blast3DPreset::OpenAirSpherical3D;
  }
  return Blast3DPreset::Urban3DDetonation;
}

Blast3DCombustionSolver::Blast3DCombustionSolver(const Blast3DConfig& cfg) : cfg_(cfg) {
  cfg_.nx = std::clamp(cfg_.nx, 8, 64);
  cfg_.ny = std::clamp(cfg_.ny, 6, 48);
  cfg_.nz = std::clamp(cfg_.nz, 8, 64);
  reset();
}

void Blast3DCombustionSolver::reset() {
  time_s_ = 0.0;
  total_combustion_j_ = 0.0;
  initial_fuel_mass_ = 0.0;
  const std::size_t n = static_cast<std::size_t>(cfg_.nx * cfg_.ny * cfg_.nz);
  cells_.assign(n, Blast3DCell{});
  scratch_.resize(n);
  panels_.clear();
  embers_.clear();

  const double eAmb = kPAmb / (cfg_.gamma_gas - 1.0);
  for (auto& c : cells_) {
    c.rho = kRhoAmb;
    c.mx = c.my = c.mz = 0.0;
    c.energy = eAmb;
    c.fuel_y = 0.0;
    c.solid = false;
    c.wall_panel_id = -1;
  }

  // Create 3D structural wall panels for urban building facade & side wings
  if (cfg_.preset != Blast3DPreset::OpenAirSpherical3D) {
    const double str = std::clamp(cfg_.wall_strength_scale, 0.2, 5.0);
    // 2x2 front reinforced wall panels + 2 side wing walls forming a 3D bunker/building
    int pid = 0;
    for (int iy = 0; iy < 2; ++iy) {
      for (int iz = 0; iz < 2; ++iz) {
        Blast3DWallPanel p;
        p.id = pid++;
        p.cx = cfg_.domain_lx_m * 0.66;
        p.cy = 1.6 + static_cast<double>(iy) * 3.0;
        p.cz = cfg_.domain_lz_m * (0.36 + static_cast<double>(iz) * 0.28);
        p.sx = 1.1;
        p.sy = 2.8;
        p.sz = 3.8;
        p.breach_overpressure_pa = (38000.0 + 12000.0 * static_cast<double>(iy)) * str;
        panels_.push_back(p);
      }
    }
    // Roof slab panel
    Blast3DWallPanel roof;
    roof.id = pid++;
    roof.cx = cfg_.domain_lx_m * 0.78;
    roof.cy = 6.2;
    roof.cz = cfg_.domain_lz_m * 0.50;
    roof.sx = 4.2;
    roof.sy = 0.9;
    roof.sz = 8.0;
    roof.breach_overpressure_pa = 52000.0 * str;
    panels_.push_back(roof);
  }
  markSolidCells();

  // Initialize 3D JWL high-explosive spherical detonation core + optional fuel-air cloud
  const double cx = (cfg_.preset == Blast3DPreset::OpenAirSpherical3D)
      ? cfg_.domain_lx_m * 0.50
      : cfg_.domain_lx_m * 0.28;
  const double cy = (cfg_.preset == Blast3DPreset::OpenAirSpherical3D)
      ? cfg_.domain_ly_m * 0.50
      : 2.2;
  const double cz = cfg_.domain_lz_m * 0.50;
  const double rCore = std::max(1.4 * dx(), 1.8);
  const double rFuel = rCore * 2.4;

  // TNT specific detonation energy ~ 4.184 MJ/kg distributed cleanly over the spherical core
  const double totalBlastJ = std::clamp(cfg_.charge_tnt_kg, 0.5, 5000.0) * 4.184e6;
  const double cellVol = dx() * dy() * dz();

  double coreWeightSum = 0.0;
  for (int iz = 0; iz < cfg_.nz; ++iz) {
    const double z = (static_cast<double>(iz) + 0.5) * dz();
    for (int iy = 0; iy < cfg_.ny; ++iy) {
      const double y = (static_cast<double>(iy) + 0.5) * dy();
      for (int ix = 0; ix < cfg_.nx; ++ix) {
        auto& c = cells_[static_cast<std::size_t>(cid(ix, iy, iz))];
        if (c.solid) continue;
        const double x = (static_cast<double>(ix) + 0.5) * dx();
        const double d = std::sqrt((x - cx) * (x - cx) + (y - cy) * (y - cy) + (z - cz) * (z - cz));
        if (d < rCore) {
          coreWeightSum += std::exp(-2.2 * (d / rCore) * (d / rCore));
        }
      }
    }
  }
  coreWeightSum = std::max(1.0, coreWeightSum);

  for (int iz = 0; iz < cfg_.nz; ++iz) {
    const double z = (static_cast<double>(iz) + 0.5) * dz();
    for (int iy = 0; iy < cfg_.ny; ++iy) {
      const double y = (static_cast<double>(iy) + 0.5) * dy();
      for (int ix = 0; ix < cfg_.nx; ++ix) {
        auto& c = cells_[static_cast<std::size_t>(cid(ix, iy, iz))];
        if (c.solid) continue;
        const double x = (static_cast<double>(ix) + 0.5) * dx();
        const double d = std::sqrt((x - cx) * (x - cx) + (y - cy) * (y - cy) + (z - cz) * (z - cz));
        if (d < rCore) {
          const double w = std::exp(-2.2 * (d / rCore) * (d / rCore)) / coreWeightSum;
          const double addedE = (totalBlastJ * 0.28) * w / cellVol;
          c.energy += addedE;
          c.rho += 3.8 * std::exp(-2.0 * (d / rCore) * (d / rCore));
        }
        if (cfg_.preset == Blast3DPreset::ThermobaricCombustion && d < rFuel) {
          const double yFuel = 0.06 * std::exp(-1.8 * (d / rFuel) * (d / rFuel));
          c.fuel_y = yFuel;
          initial_fuel_mass_ += c.rho * yFuel * cellVol;
        }
      }
    }
  }

  // Spawn 48 glowing 3D combustion embers / fragments radiating outward from detonation center
  for (int k = 0; k < 48; ++k) {
    const double phi = static_cast<double>(k) * 2.39996323;
    const double costh = 1.0 - 2.0 * (static_cast<double>(k) + 0.5) / 48.0;
    const double sinth = std::sqrt(std::max(0.0, 1.0 - costh * costh));
    const double spd = 110.0 + 75.0 * static_cast<double>(k % 5);
    Blast3DEmber em;
    em.x = cx + 0.5 * sinth * std::cos(phi);
    em.y = std::max(0.3, cy + 0.5 * costh);
    em.z = cz + 0.5 * sinth * std::sin(phi);
    em.vx = spd * sinth * std::cos(phi);
    em.vy = std::max(15.0, spd * costh + 35.0);
    em.vz = spd * sinth * std::sin(phi);
    em.temp_k = 2400.0 + 400.0 * static_cast<double>(k % 3);
    embers_.push_back(em);
  }

  refreshSummary();
}

void Blast3DCombustionSolver::markSolidCells() {
  for (auto& c : cells_) {
    c.solid = false;
    c.wall_panel_id = -1;
  }
  for (const auto& p : panels_) {
    if (p.breached) continue;
    for (int iz = 0; iz < cfg_.nz; ++iz) {
      const double z = (static_cast<double>(iz) + 0.5) * dz();
      if (std::abs(z - p.cz) > 0.5 * p.sz) continue;
      for (int iy = 0; iy < cfg_.ny; ++iy) {
        const double y = (static_cast<double>(iy) + 0.5) * dy();
        if (std::abs(y - p.cy) > 0.5 * p.sy) continue;
        for (int ix = 0; ix < cfg_.nx; ++ix) {
          const double x = (static_cast<double>(ix) + 0.5) * dx();
          if (std::abs(x - p.cx) > 0.5 * p.sx) continue;
          auto& c = cells_[static_cast<std::size_t>(cid(ix, iy, iz))];
          c.solid = true;
          c.wall_panel_id = p.id;
        }
      }
    }
  }
}

double Blast3DCombustionSolver::cellPressurePa(int ix, int iy, int iz) const noexcept {
  const auto& c = cells_[static_cast<std::size_t>(cid(ix, iy, iz))];
  if (c.solid) return kPAmb;
  const double rho = std::max(0.05, c.rho);
  const double ke = 0.5 * (c.mx * c.mx + c.my * c.my + c.mz * c.mz) / rho;
  return std::max(5000.0, (cfg_.gamma_gas - 1.0) * (c.energy - ke));
}

double Blast3DCombustionSolver::cellTemperatureK(int ix, int iy, int iz) const noexcept {
  const auto& c = cells_[static_cast<std::size_t>(cid(ix, iy, iz))];
  if (c.solid) return 293.15;
  const double p = cellPressurePa(ix, iy, iz);
  return std::clamp(p / (std::max(0.05, c.rho) * kRGas), 150.0, 9000.0);
}

void Blast3DCombustionSolver::sweepAxis(int axis, double dt) {
  const double gamma = cfg_.gamma_gas;
  const double h = (axis == 0) ? dx() : (axis == 1 ? dy() : dz());
  const int nDim = (axis == 0) ? cfg_.nx : (axis == 1 ? cfg_.ny : cfg_.nz);
  scratch_ = cells_;

  auto getConsAxis = [&](const Blast3DCell& c) -> Cons5 {
    if (axis == 0) return {c.rho, c.mx, c.my, c.mz, c.energy};
    if (axis == 1) return {c.rho, c.my, c.mz, c.mx, c.energy};
    return {c.rho, c.mz, c.mx, c.my, c.energy};
  };
  auto putConsAxis = [&](Blast3DCell& c, const Cons5& u) {
    c.rho = std::max(0.05, u.rho);
    if (axis == 0) { c.mx = u.m1; c.my = u.m2; c.mz = u.m3; }
    else if (axis == 1) { c.my = u.m1; c.mz = u.m2; c.mx = u.m3; }
    else { c.mz = u.m1; c.mx = u.m2; c.my = u.m3; }
    const double ke = 0.5 * (c.mx * c.mx + c.my * c.my + c.mz * c.mz) / c.rho;
    c.energy = std::max(ke + 5000.0 / (gamma - 1.0), u.E);
  };

  const int nA = (axis == 0) ? cfg_.ny : (axis == 1 ? cfg_.nz : cfg_.nx);
  const int nB = (axis == 0) ? cfg_.nz : (axis == 1 ? cfg_.nx : cfg_.ny);
  std::vector<Prim5> prim(static_cast<std::size_t>(nDim));
  std::vector<bool> isSol(static_cast<std::size_t>(nDim));
  std::vector<Cons5> flux(static_cast<std::size_t>(nDim + 1));
  std::vector<double> fuelLine(static_cast<std::size_t>(nDim));

  auto cellAt = [&](int s, int a, int b) -> int {
    if (axis == 0) return cid(s, a, b);
    if (axis == 1) return cid(b, s, a);
    return cid(a, b, s);
  };

  for (int b = 0; b < nB; ++b) {
    for (int a = 0; a < nA; ++a) {
      for (int s = 0; s < nDim; ++s) {
        const auto& c = cells_[static_cast<std::size_t>(cellAt(s, a, b))];
        isSol[static_cast<std::size_t>(s)] = c.solid;
        prim[static_cast<std::size_t>(s)] = toPrim(getConsAxis(c), gamma);
        fuelLine[static_cast<std::size_t>(s)] = c.fuel_y;
      }

      for (int f = 0; f <= nDim; ++f) {
        Prim5 wL{}, wR{};
        if (f == 0) {
          wR = prim[0];
          wL = wR;
          if (axis == 1) wL.u1 = -wR.u1;  // Rigid reflective ground at y = 0 (creates true Mach stem!)
        } else if (f == nDim) {
          wL = prim[static_cast<std::size_t>(nDim - 1)];
          wR = wL;  // Outflow transmissive boundary
        } else if (isSol[static_cast<std::size_t>(f - 1)] && isSol[static_cast<std::size_t>(f)]) {
          flux[static_cast<std::size_t>(f)] = {0, 0, 0, 0, 0};
          continue;
        } else if (isSol[static_cast<std::size_t>(f - 1)]) {
          wR = prim[static_cast<std::size_t>(f)];
          wL = wR;
          wL.u1 = -wR.u1;
        } else if (isSol[static_cast<std::size_t>(f)]) {
          wL = prim[static_cast<std::size_t>(f - 1)];
          wR = wL;
          wR.u1 = -wL.u1;
        } else {
          // 2nd-order MUSCL-Minmod reconstruction when interior stencil is clear of walls
          wL = prim[static_cast<std::size_t>(f - 1)];
          wR = prim[static_cast<std::size_t>(f)];
          if (f >= 2 && !isSol[static_cast<std::size_t>(f - 2)]) {
            const auto& wm = prim[static_cast<std::size_t>(f - 2)];
            wL.rho += 0.5 * minmod(wL.rho - wm.rho, wR.rho - wL.rho);
            wL.u1  += 0.5 * minmod(wL.u1 - wm.u1, wR.u1 - wL.u1);
            wL.p   += 0.5 * minmod(wL.p - wm.p, wR.p - wL.p);
          }
          if (f + 1 < nDim && !isSol[static_cast<std::size_t>(f + 1)]) {
            const auto& wp = prim[static_cast<std::size_t>(f + 1)];
            wR.rho -= 0.5 * minmod(wR.rho - wL.rho, wp.rho - wR.rho);
            wR.u1  -= 0.5 * minmod(wR.u1 - wL.u1, wp.u1 - wR.u1);
            wR.p   -= 0.5 * minmod(wR.p - wL.p, wp.p - wR.p);
          }
          wL.rho = std::max(0.05, wL.rho);
          wR.rho = std::max(0.05, wR.rho);
          wL.p = std::max(5000.0, wL.p);
          wR.p = std::max(5000.0, wR.p);
        }
        flux[static_cast<std::size_t>(f)] = hllcFlux(wL, wR, gamma);
      }

      const double dth = dt / h;
      for (int s = 0; s < nDim; ++s) {
        if (isSol[static_cast<std::size_t>(s)]) continue;
        const int idx = cellAt(s, a, b);
        Cons5 u = getConsAxis(cells_[static_cast<std::size_t>(idx)]);
        const Cons5& fl = flux[static_cast<std::size_t>(s)];
        const Cons5& fr = flux[static_cast<std::size_t>(s + 1)];
        u.rho -= dth * (fr.rho - fl.rho);
        u.m1  -= dth * (fr.m1 - fl.m1);
        u.m2  -= dth * (fr.m2 - fl.m2);
        u.m3  -= dth * (fr.m3 - fl.m3);
        u.E   -= dth * (fr.E - fl.E);
        putConsAxis(scratch_[static_cast<std::size_t>(idx)], u);

        // Passive upwind advection of fuel mass fraction Y_f
        const double yL = (s > 0 && !isSol[static_cast<std::size_t>(s - 1)]) ? fuelLine[static_cast<std::size_t>(s - 1)] : fuelLine[static_cast<std::size_t>(s)];
        const double yR = (s + 1 < nDim && !isSol[static_cast<std::size_t>(s + 1)]) ? fuelLine[static_cast<std::size_t>(s + 1)] : fuelLine[static_cast<std::size_t>(s)];
        const double fyL = (fl.rho >= 0.0) ? (fl.rho * yL) : (fl.rho * fuelLine[static_cast<std::size_t>(s)]);
        const double fyR = (fr.rho >= 0.0) ? (fr.rho * fuelLine[static_cast<std::size_t>(s)]) : (fr.rho * yR);
        const double rhoY = std::max(0.0, cells_[static_cast<std::size_t>(idx)].rho * fuelLine[static_cast<std::size_t>(s)] - dth * (fyR - fyL));
        scratch_[static_cast<std::size_t>(idx)].fuel_y = std::clamp(rhoY / std::max(0.05, scratch_[static_cast<std::size_t>(idx)].rho), 0.0, 1.0);
      }
    }
  }
  cells_.swap(scratch_);
}

void Blast3DCombustionSolver::applyArrheniusCombustion(double dt) {
  if (cfg_.preset != Blast3DPreset::ThermobaricCombustion) return;
  // Single-step global Arrhenius reaction: k = A * exp(-Ta / T), heat of combustion Q = 31 MJ/kg (Al/hydrocarbon aerosol)
  constexpr double kPreExp = 2.8e4;        // 1/s
  constexpr double kActTemp = 4800.0;      // E_a / R (K)
  constexpr double kHeatComb = 3.1e7;      // J/kg
  const double cellVol = dx() * dy() * dz();

  for (int iz = 0; iz < cfg_.nz; ++iz) {
    for (int iy = 0; iy < cfg_.ny; ++iy) {
      for (int ix = 0; ix < cfg_.nx; ++ix) {
        auto& c = cells_[static_cast<std::size_t>(cid(ix, iy, iz))];
        if (c.solid || c.fuel_y <= 1e-5) continue;
        const double T = cellTemperatureK(ix, iy, iz);
        if (T < 480.0) continue;  // Below auto-ignition threshold
        const double rate = kPreExp * std::exp(-kActTemp / T);
        const double burnFrac = 1.0 - std::exp(-rate * dt);
        const double dY = c.fuel_y * std::clamp(burnFrac, 0.0, 0.5);
        c.fuel_y -= dY;
        const double dE = c.rho * dY * kHeatComb;
        c.energy += dE;
        total_combustion_j_ += dE * cellVol;
      }
    }
  }
}

void Blast3DCombustionSolver::updateStructuralPanelsAndEmbers(double dt) {
  bool anyBreachedNow = false;
  for (auto& p : panels_) {
    if (!p.breached) {
      // Sample incident + reflected gas pressure in cells immediately bordering the panel
      double maxP = kPAmb;
      const int ix0 = std::max(0, static_cast<int>(std::floor((p.cx - 0.5 * p.sx) / dx())) - 1);
      const int ix1 = std::min(cfg_.nx - 1, static_cast<int>(std::floor((p.cx + 0.5 * p.sx) / dx())) + 1);
      const int iy0 = std::max(0, static_cast<int>(std::floor((p.cy - 0.5 * p.sy) / dy())));
      const int iy1 = std::min(cfg_.ny - 1, static_cast<int>(std::floor((p.cy + 0.5 * p.sy) / dy())));
      const int iz0 = std::max(0, static_cast<int>(std::floor((p.cz - 0.5 * p.sz) / dz())));
      const int iz1 = std::min(cfg_.nz - 1, static_cast<int>(std::floor((p.cz + 0.5 * p.sz) / dz())));
      for (int iz = iz0; iz <= iz1; ++iz) {
        for (int iy = iy0; iy <= iy1; ++iy) {
          for (int ix = ix0; ix <= ix1; ++ix) {
            const auto& c = cells_[static_cast<std::size_t>(cid(ix, iy, iz))];
            if (!c.solid) maxP = std::max(maxP, cellPressurePa(ix, iy, iz));
          }
        }
      }
      p.peak_pressure_pa = std::max(p.peak_pressure_pa, maxP);
      if (maxP - kPAmb >= p.breach_overpressure_pa) {
        p.breached = true;
        p.vx = 18.0 + 0.00018 * (maxP - kPAmb);
        p.vy = 5.0;
        p.vz = (p.cz - 0.5 * cfg_.domain_lz_m) * 1.4;
        anyBreachedNow = true;
      }
    } else {
      p.vy -= 9.81 * dt;
      p.cx += p.vx * dt;
      p.cy = std::max(0.5 * p.sy, p.cy + p.vy * dt);
      p.cz += p.vz * dt;
      p.rot_rad += 2.2 * dt;
    }
  }
  if (anyBreachedNow) {
    markSolidCells();
  }

  for (auto& em : embers_) {
    const double drag = std::exp(-1.8 * dt);
    em.vx *= drag;
    em.vy = em.vy * drag - 9.81 * dt;
    em.vz *= drag;
    em.x += em.vx * dt;
    em.y = std::max(0.1, em.y + em.vy * dt);
    em.z += em.vz * dt;
    em.temp_k = std::max(550.0, em.temp_k * std::exp(-18.0 * dt));
  }
}

Blast3DSummary Blast3DCombustionSolver::step(double dt_s) {
  const double target_dt = std::clamp(dt_s, 1e-5, 0.004);
  double rem = target_dt;
  const double hMin = std::min({dx(), dy(), dz()});

  int guard = 0;
  while (rem > 1e-7 && guard < 24) {
    ++guard;
    double maxWave = 340.0;
    for (int iz = 0; iz < cfg_.nz; ++iz) {
      for (int iy = 0; iy < cfg_.ny; ++iy) {
        for (int ix = 0; ix < cfg_.nx; ++ix) {
          const auto& c = cells_[static_cast<std::size_t>(cid(ix, iy, iz))];
          if (c.solid) continue;
          const double rho = std::max(0.05, c.rho);
          const double u = std::abs(c.mx) / rho;
          const double v = std::abs(c.my) / rho;
          const double w = std::abs(c.mz) / rho;
          const double p = cellPressurePa(ix, iy, iz);
          const double a = std::sqrt(cfg_.gamma_gas * p / rho);
          maxWave = std::max(maxWave, std::max({u, v, w}) + a);
        }
      }
    }
    const double dtCfl = 0.38 * hMin / std::max(100.0, maxWave);
    const double dt = std::min(rem, dtCfl);

    // Strang-like cyclic directional splitting X -> Y -> Z
    sweepAxis(0, dt);
    sweepAxis(1, dt);
    sweepAxis(2, dt);
    applyArrheniusCombustion(dt);
    updateStructuralPanelsAndEmbers(dt);

    time_s_ += dt;
    rem -= dt;
  }

  refreshSummary();
  return summary_;
}

void Blast3DCombustionSolver::refreshSummary() {
  Blast3DSummary s{};
  s.sim_time_s = time_s_;
  s.cell_count = static_cast<int>(cells_.size());
  s.total_panels = static_cast<int>(panels_.size());
  s.combustion_energy_mj = total_combustion_j_ * 1e-6;

  for (const auto& p : panels_) {
    if (p.breached) ++s.breached_panels;
  }

  double remFuelMass = 0.0;
  const double cellVol = dx() * dy() * dz();
  for (int iz = 0; iz < cfg_.nz; ++iz) {
    for (int iy = 0; iy < cfg_.ny; ++iy) {
      for (int ix = 0; ix < cfg_.nx; ++ix) {
        const auto& c = cells_[static_cast<std::size_t>(cid(ix, iy, iz))];
        if (c.solid) continue;
        const double p = cellPressurePa(ix, iy, iz);
        const double T = cellTemperatureK(ix, iy, iz);
        const double rho = std::max(0.05, c.rho);
        const double spd = std::sqrt(c.mx * c.mx + c.my * c.my + c.mz * c.mz) / rho;
        const double a = std::sqrt(cfg_.gamma_gas * p / rho);
        s.peak_overpressure_kpa = std::max(s.peak_overpressure_kpa, (p - kPAmb) * 1e-3);
        s.peak_temp_k = std::max(s.peak_temp_k, T);
        s.peak_mach = std::max(s.peak_mach, spd / std::max(50.0, a));
        remFuelMass += c.rho * c.fuel_y * cellVol;
      }
    }
  }
  s.remaining_fuel_pct = (initial_fuel_mass_ > 1e-6)
      ? std::clamp(100.0 * remFuelMass / initial_fuel_mass_, 0.0, 100.0)
      : 0.0;
  summary_ = s;
}

}  // namespace ms
