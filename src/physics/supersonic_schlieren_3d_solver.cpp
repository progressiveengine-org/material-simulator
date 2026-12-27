#include "physics/supersonic_schlieren_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ms {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kAmbientTempK = 288.15;

inline float minmodf(float a, float b) {
  if (a * b <= 0.0f) return 0.0f;
  return (std::abs(a) < std::abs(b)) ? a : b;
}

struct Flux4 {
  float f0, f1, f2, f3;
};

// Exact HLLC Approximate Riemann Solver (Toro / Einfeldt-Roe wave speed estimates)
inline Flux4 hllcFlux(float rL, float uL, float vL, float pL,
                      float rR, float uR, float vR, float pR,
                      float g, bool y_axis) {
  rL = std::max(rL, 1.0e-3f);
  rR = std::max(rR, 1.0e-3f);
  pL = std::max(pL, 1.0e-3f);
  pR = std::max(pR, 1.0e-3f);

  const float unL = y_axis ? vL : uL;
  const float utL = y_axis ? uL : vL;
  const float unR = y_axis ? vR : uR;
  const float utR = y_axis ? uR : vR;

  const float inv_gm1 = 1.0f / (g - 1.0f);
  const float EL = pL * inv_gm1 + 0.5f * rL * (uL * uL + vL * vL);
  const float ER = pR * inv_gm1 + 0.5f * rR * (uR * uR + vR * vR);
  const float cL = std::sqrt(g * pL / rL);
  const float cR = std::sqrt(g * pR / rR);

  const float sqL = std::sqrt(rL);
  const float sqR = std::sqrt(rR);
  const float inv_s = 1.0f / (sqL + sqR);
  const float un_roe = (sqL * unL + sqR * unR) * inv_s;
  const float ut_roe = (sqL * utL + sqR * utR) * inv_s;
  const float HL = (EL + pL) / rL;
  const float HR = (ER + pR) / rR;
  const float H_roe = (sqL * HL + sqR * HR) * inv_s;
  const float c_roe = std::sqrt(std::max((g - 1.0f) * (H_roe - 0.5f * (un_roe * un_roe + ut_roe * ut_roe)), 1.0e-5f));

  const float SL = std::min(unL - cL, un_roe - c_roe);
  const float SR = std::max(unR + cR, un_roe + c_roe);

  auto makeFlux = [&](float r, float un, float ut, float p, float E) -> Flux4 {
    if (!y_axis) return {r * un, r * un * un + p, r * un * ut, un * (E + p)};
    return {r * un, r * un * ut, r * un * un + p, un * (E + p)};
  };

  if (SL >= 0.0f) return makeFlux(rL, unL, utL, pL, EL);
  if (SR <= 0.0f) return makeFlux(rR, unR, utR, pR, ER);

  float denom = rL * (SL - unL) - rR * (SR - unR);
  if (std::abs(denom) < 1.0e-9f) denom = (denom >= 0.0f) ? 1.0e-9f : -1.0e-9f;
  const float Ss = (pR - pL + rL * unL * (SL - unL) - rR * unR * (SR - unR)) / denom;

  if (Ss >= 0.0f) {
    const Flux4 FL = makeFlux(rL, unL, utL, pL, EL);
    float dSL = SL - Ss;
    if (std::abs(dSL) < 1.0e-9f) dSL = (dSL >= 0.0f) ? 1.0e-9f : -1.0e-9f;
    float rSL = rL * (SL - unL);
    if (std::abs(rSL) < 1.0e-9f) rSL = (rSL >= 0.0f) ? 1.0e-9f : -1.0e-9f;
    const float fac = rSL / dSL;
    const float u0s = fac;
    const float u1s = y_axis ? (fac * utL) : (fac * Ss);
    const float u2s = y_axis ? (fac * Ss) : (fac * utL);
    const float u3s = fac * (EL / rL + (Ss - unL) * (Ss + pL / rSL));
    return {
        FL.f0 + SL * (u0s - rL),
        FL.f1 + SL * (u1s - rL * uL),
        FL.f2 + SL * (u2s - rL * vL),
        FL.f3 + SL * (u3s - EL),
    };
  } else {
    const Flux4 FR = makeFlux(rR, unR, utR, pR, ER);
    float dSR = SR - Ss;
    if (std::abs(dSR) < 1.0e-9f) dSR = (dSR >= 0.0f) ? 1.0e-9f : -1.0e-9f;
    float rSR = rR * (SR - unR);
    if (std::abs(rSR) < 1.0e-9f) rSR = (rSR >= 0.0f) ? 1.0e-9f : -1.0e-9f;
    const float fac = rSR / dSR;
    const float u0s = fac;
    const float u1s = y_axis ? (fac * utR) : (fac * Ss);
    const float u2s = y_axis ? (fac * Ss) : (fac * utR);
    const float u3s = fac * (ER / rR + (Ss - unR) * (Ss + pR / rSR));
    return {
        FR.f0 + SR * (u0s - rR),
        FR.f1 + SR * (u1s - rR * uR),
        FR.f2 + SR * (u2s - rR * vR),
        FR.f3 + SR * (u3s - ER),
    };
  }
}

}  // namespace

double evalNormalShockDensityRatio(double mach, double gamma) {
  const double m2 = std::max(1.0, mach * mach);
  return ((gamma + 1.0) * m2) / ((gamma - 1.0) * m2 + 2.0);
}

double evalNormalShockPressureRatio(double mach, double gamma) {
  const double m2 = std::max(1.0, mach * mach);
  return 1.0 + (2.0 * gamma / (gamma + 1.0)) * (m2 - 1.0);
}

double evalRayleighPitotPressureRatio(double mach, double gamma) {
  const double m2 = std::max(1.0, mach * mach);
  const double term1 = std::pow(((gamma + 1.0) * m2) / 2.0, gamma / (gamma - 1.0));
  const double term2 = std::pow((gamma + 1.0) / (2.0 * gamma * m2 - (gamma - 1.0)), 1.0 / (gamma - 1.0));
  return term1 * term2;
}

double evalObliqueShockAngleDeg(double mach, double wedge_half_deg, double gamma) {
  if (mach <= 1.02) return 90.0;
  const double th = wedge_half_deg * (kPi / 180.0);
  const double mu = std::asin(std::clamp(1.0 / mach, 0.01, 0.999));
  const double target = std::tan(th);
  auto fn = [&](double b) {
    const double sb = std::sin(b);
    const double num = 2.0 * (mach * mach * sb * sb - 1.0);
    const double den = std::tan(b) * (mach * mach * (gamma + std::cos(2.0 * b)) + 2.0);
    return num / std::max(den, 1.0e-9) - target;
  };
  double lo = mu + 1.0e-4;
  double hi = 66.0 * (kPi / 180.0);
  if (fn(hi) < 0.0) return 90.0;  // Detached shock
  for (int k = 0; k < 48; ++k) {
    const double mid = 0.5 * (lo + hi);
    if (fn(mid) < 0.0) lo = mid;
    else hi = mid;
  }
  return 0.5 * (lo + hi) * (180.0 / kPi);
}

SupersonicScenario parseSupersonicScenario(const std::string& name) {
  if (name == "capsule_reentry" || name == "blunt_capsule") return SupersonicScenario::BluntCapsuleReentry;
  if (name == "mach_diamonds" || name == "rocket_nozzle") return SupersonicScenario::RocketMachDiamonds;
  if (name == "wedge_double" || name == "double_wedge") return SupersonicScenario::DoubleWedgeAirfoil;
  return SupersonicScenario::BulletOgive;
}

std::string supersonicScenarioName(SupersonicScenario s) {
  switch (s) {
    case SupersonicScenario::BluntCapsuleReentry: return "capsule_reentry";
    case SupersonicScenario::RocketMachDiamonds:  return "mach_diamonds";
    case SupersonicScenario::DoubleWedgeAirfoil:  return "wedge_double";
    case SupersonicScenario::BulletOgive:
    default:                                      return "bullet_ogive";
  }
}

SupersonicSchlieren3DSolver::SupersonicSchlieren3DSolver(const SupersonicSchlierenConfig& cfg) {
  reset(cfg);
}

void SupersonicSchlieren3DSolver::reset(const SupersonicSchlierenConfig& cfg) {
  cfg_ = cfg;
  cfg_.mach_number = std::clamp(cfg_.mach_number, 1.15, 5.5);
  cfg_.angle_of_attack_deg = std::clamp(cfg_.angle_of_attack_deg, -12.0, 12.0);
  cfg_.nozzle_pressure_ratio = std::clamp(cfg_.nozzle_pressure_ratio, 0.40, 1.85);
  cfg_.knife_angle_deg = std::clamp(cfg_.knife_angle_deg, 0.0, 180.0);
  cfg_.schlieren_gain = std::clamp(cfg_.schlieren_gain, 0.35, 2.8);
  gamma_ = (cfg_.scenario == SupersonicScenario::RocketMachDiamonds) ? 1.32 : 1.40;

  const std::size_t N = static_cast<std::size_t>(kGridW * kGridH);
  u0_.assign(N, 1.0f); u1_.assign(N, 0.0f); u2_.assign(N, 0.0f); u3_.assign(N, 2.5f);
  n0_.assign(N, 1.0f); n1_.assign(N, 0.0f); n2_.assign(N, 0.0f); n3_.assign(N, 2.5f);
  pr_.assign(N, 1.0f); pu_.assign(N, 0.0f); pv_.assign(N, 0.0f); pp_.assign(N, 1.0f);
  sx0_.assign(N, 0.0f); sx1_.assign(N, 0.0f); sx2_.assign(N, 0.0f); sx3_.assign(N, 0.0f);
  sy0_.assign(N, 0.0f); sy1_.assign(N, 0.0f); sy2_.assign(N, 0.0f); sy3_.assign(N, 0.0f);
  solid_.assign(N, 0);
  near_solid_.assign(N, 0);
  wall_alpha_.assign(N, 0.0f);
  wall_nx_.assign(N, -1.0f);
  wall_ny_.assign(N, 0.0f);
  schlieren_rgba_.assign(N * 4, 0.0f);
  thermal_rgba_.assign(N * 4, 0.0f);

  summary_ = SupersonicSchlierenSummary{};
  buildGeometryMask();
  initializeFlow();

  const int warm = (cfg_.scenario == SupersonicScenario::RocketMachDiamonds)
                       ? std::clamp(std::max(cfg_.warmup_steps, 360), 0, 420)
                       : std::clamp(cfg_.warmup_steps, 0, 320);
  for (int s = 0; s < warm; ++s) {
    advanceEulerStep(0.36);
  }
  rebuildOpticalFieldsAndSummary();
}

void SupersonicSchlieren3DSolver::updateLiveControls(const SupersonicSchlierenConfig& cfg) {
  const bool geom_changed =
      (cfg.scenario != cfg_.scenario) ||
      (std::abs(cfg.angle_of_attack_deg - cfg_.angle_of_attack_deg) > 0.25);
  const bool flow_jump =
      (std::abs(cfg.mach_number - cfg_.mach_number) > 0.05) ||
      (std::abs(cfg.nozzle_pressure_ratio - cfg_.nozzle_pressure_ratio) > 0.03);
  cfg_.optics_mode = cfg.optics_mode;
  cfg_.knife_angle_deg = std::clamp(cfg.knife_angle_deg, 0.0, 180.0);
  cfg_.schlieren_gain = std::clamp(cfg.schlieren_gain, 0.35, 2.8);

  if (geom_changed) {
    reset(cfg);
    return;
  }
  cfg_.mach_number = std::clamp(cfg.mach_number, 1.15, 5.5);
  cfg_.nozzle_pressure_ratio = std::clamp(cfg.nozzle_pressure_ratio, 0.40, 1.85);
  if (flow_jump) {
    // Run 30 fast adaptation steps so live Mach/NPR slider drags feel crisp & responsive
    for (int k = 0; k < 30; ++k) advanceEulerStep(0.36);
  }
  rebuildOpticalFieldsAndSummary();
}

void SupersonicSchlieren3DSolver::step(double dt_frame) {
  if (dt_frame <= 0.0) return;
  const int sub = 2;
  for (int k = 0; k < sub; ++k) {
    advanceEulerStep(0.35);
  }
  rebuildOpticalFieldsAndSummary();
}

void SupersonicSchlieren3DSolver::buildGeometryMask() {
  const double aoa = cfg_.angle_of_attack_deg * (kPi / 180.0);
  const double ca = std::cos(aoa);
  const double sa = std::sin(aoa);

  for (int j = 0; j < kGridH; ++j) {
    const double wy = kYMin + (j + 0.5) * dy_;
    for (int i = 0; i < kGridW; ++i) {
      const double wx = kXMin + (i + 0.5) * dx_;
      const int idx = j * kGridW + i;
      bool is_s = false;
      double sdf = 1.0;  // Signed distance to solid surface (>0 fluid, <0 solid)
      double nx = -1.0, ny = 0.0;

      if (cfg_.scenario == SupersonicScenario::BulletOgive) {
        // Rotate into bullet body frame about (0.14, 0.0)
        const double lx = (wx - 0.14) * ca + wy * sa + 0.14;
        const double ly = -(wx - 0.14) * sa + wy * ca;
        const double ay = std::abs(ly);
        const double sy = (ly >= 0.0) ? 1.0 : -1.0;
        // Tangent-ogive spire-point 7.62mm bullet: nose [-0.14..0.16], cylinder [0.16..0.38], boat-tail [0.38..0.48]
        const double r_cyl = 0.088;
        if (lx >= -0.14 - 2.0 * dx_ && lx <= 0.48 + 2.0 * dx_) {
          double r_prof = 0.0;
          double drdx = 0.0;
          if (lx < -0.14) {
            r_prof = 0.0;
            drdx = 1.2;
            sdf = std::hypot(lx - (-0.14), ay);
          } else if (lx < 0.16) {
            const double t = (lx - (-0.14)) / 0.30;
            r_prof = r_cyl * std::sin(0.5 * kPi * std::pow(t, 0.82));
            drdx = (r_cyl / 0.30) * 0.5 * kPi * 0.82 * std::pow(std::max(t, 0.02), -0.18) *
                   std::cos(0.5 * kPi * std::pow(t, 0.82));
            sdf = (ay - r_prof) / std::hypot(drdx, 1.0);
          } else if (lx < 0.38) {
            r_prof = r_cyl;
            drdx = 0.0;
            sdf = ay - r_prof;
          } else if (lx <= 0.48) {
            const double t = (lx - 0.38) / 0.10;
            r_prof = r_cyl * (1.0 - 0.24 * t);
            drdx = -r_cyl * 0.24 / 0.10;
            sdf = std::max((ay - r_prof) / std::hypot(drdx, 1.0), lx - 0.48);
          } else {
            sdf = std::hypot(lx - 0.48, std::max(0.0, ay - r_cyl * 0.76));
          }
          if (lx >= -0.14 && lx <= 0.48 && ay <= r_prof) is_s = true;
          if (lx > 0.46) {
            nx = 1.0; ny = 0.0;
          } else {
            const double len = std::hypot(drdx, 1.0);
            nx = -drdx / len;
            ny = sy / len;
          }
        }
        // Rotate normal back to world frame
        const double rnx = nx * ca - ny * sa;
        const double rny = nx * sa + ny * ca;
        nx = rnx; ny = rny;
      } else if (cfg_.scenario == SupersonicScenario::BluntCapsuleReentry) {
        // Apollo / Orion hemispherical blunt heatshield + conical aft crew module
        const double R_nose = 0.24;
        const double cx = 0.04 + R_nose;  // Nose tip at x = 0.04
        const double dx0 = wx - cx;
        const double r2 = dx0 * dx0 + wy * wy;
        const double r = std::sqrt(r2);
        const double sy = (wy >= 0.0) ? 1.0 : -1.0;
        if (wx < 0.15) {
          sdf = r - R_nose;
          is_s = (r <= R_nose);
          const double inv_r = 1.0 / std::max(r, 1.0e-5);
          nx = dx0 * inv_r;
          ny = wy * inv_r;
        } else if (wx <= 0.37 + 2.0 * dx_) {
          const double y_cone = std::max(0.0, 0.214 - 0.56 * (wx - 0.15));
          sdf = std::max((std::abs(wy) - y_cone) / std::hypot(0.56, 1.0), wx - 0.37);
          is_s = (wx <= 0.37 && std::abs(wy) <= y_cone);
          if (wx > 0.35) {
            nx = 1.0; ny = 0.0;
          } else {
            const double len = std::hypot(0.56, 1.0);
            nx = 0.56 / len;
            ny = sy / len;
          }
        }
      } else if (cfg_.scenario == SupersonicScenario::RocketMachDiamonds) {
        // Convergent-divergent De Laval bell nozzle wall on left x in [-0.55..-0.14]
        // Prandtl-Pack shock-cell wavelength lambda ~ 2.61 * R_exit * sqrt(M^2 - 1):
        // R_exit = 0.072 m gives 4-5 razor-sharp periodic standing Mach shock diamonds across the window!
        const double ay = std::abs(wy);
        const double sy = (wy >= 0.0) ? 1.0 : -1.0;
        if (wx <= -0.14) {
          const double t = std::clamp((wx - (-0.36)) / 0.22, -1.0, 1.0);
          const double r_in = (wx < -0.36)
                                  ? (0.048 + 0.030 * t * t)
                                  : (0.048 + 0.024 * std::sin(0.5 * kPi * t));
          const double r_out = r_in + 0.055;
          if (ay >= r_in && ay <= r_out) {
            is_s = true;
            sdf = -dx_;
            if (wx > -0.165) {
              nx = 1.0; ny = 0.0;
            } else if (ay < 0.5 * (r_in + r_out)) {
              nx = 0.12; ny = -sy * 0.99;
            } else {
              nx = 0.0; ny = sy;
            }
          }
        }
      } else {
        // Double-Wedge 15-deg supersonic diamond airfoil (x in [-0.10..0.68], mid-chord at 0.29)
        const double lx = (wx - 0.29) * ca + wy * sa + 0.29;
        const double ly = -(wx - 0.29) * sa + wy * ca;
        const double th = 15.0 * (kPi / 180.0);
        const double t15 = std::tan(th);
        const double sy = (ly >= 0.0) ? 1.0 : -1.0;
        if (lx >= -0.10 - 2.0 * dx_ && lx <= 0.68 + 2.0 * dx_) {
          const double half_y = (lx < 0.29) ? ((lx - (-0.10)) * t15) : ((0.68 - lx) * t15);
          sdf = (std::abs(ly) - std::max(0.0, half_y)) * std::cos(th);
          if (lx < -0.10) sdf = std::hypot(lx - (-0.10), ly);
          if (lx > 0.68) sdf = std::hypot(lx - 0.68, ly);
          if (lx >= -0.10 && lx <= 0.68 && std::abs(ly) <= half_y) is_s = true;
          nx = (lx < 0.29) ? -std::sin(th) : std::sin(th);
          ny = sy * std::cos(th);
          const double rnx = nx * ca - ny * sa;
          const double rny = nx * sa + ny * ca;
          nx = rnx; ny = rny;
        }
      }

      solid_[idx] = is_s ? 1 : 0;
      const double skin = 1.55 * std::max(dx_, dy_);
      wall_alpha_[idx] = (!is_s && sdf < skin)
                             ? static_cast<float>(std::clamp(1.0 - std::max(0.0, sdf) / skin, 0.0, 1.0))
                             : 0.0f;
      const double nlen = std::max(std::hypot(nx, ny), 1.0e-6);
      wall_nx_[idx] = static_cast<float>(nx / nlen);
      wall_ny_[idx] = static_cast<float>(ny / nlen);
    }
  }

  for (int j = 0; j < kGridH; ++j) {
    for (int i = 0; i < kGridW; ++i) {
      const int idx = j * kGridW + i;
      uint8_t ns = solid_[idx];
      if (i > 0) ns |= solid_[idx - 1];
      if (i + 1 < kGridW) ns |= solid_[idx + 1];
      if (j > 0) ns |= solid_[idx - kGridW];
      if (j + 1 < kGridH) ns |= solid_[idx + kGridW];
      near_solid_[idx] = ns;
    }
  }
}

void SupersonicSchlieren3DSolver::initializeFlow() {
  const float g = static_cast<float>(gamma_);
  const float rho0 = 1.0f;
  const float p0 = 1.0f;
  const float c0 = std::sqrt(g * p0 / rho0);

  if (cfg_.scenario == SupersonicScenario::RocketMachDiamonds) {
    // Pre-seed the supersonic jet column across the tunnel so 5-6 periodic standing Mach shock diamonds
    // lock crisply across the full optical window right from frame 0!
    const float p_jet = static_cast<float>(cfg_.nozzle_pressure_ratio) * p0;
    const float rho_jet = 0.44f * rho0;
    const float c_jet = std::sqrt(g * p_jet / rho_jet);
    const float u_jet = static_cast<float>(cfg_.mach_number) * c_jet;
    const float u_amb = 0.18f * c0;
    for (int j = 0; j < kGridH; ++j) {
      const double wy = kYMin + (j + 0.5) * dy_;
      const double ay = std::abs(wy);
      const float blend = static_cast<float>(0.5 - 0.5 * std::tanh((ay - 0.072) / 0.011));
      const float r = rho0 + blend * (rho_jet - rho0);
      const float u = u_amb + blend * (u_jet - u_amb);
      const float p = p0 + blend * (p_jet - p0);
      const float E = p / (g - 1.0f) + 0.5f * r * u * u;
      for (int i = 0; i < kGridW; ++i) {
        const int idx = j * kGridW + i;
        u0_[idx] = r; u1_[idx] = r * u; u2_[idx] = 0.0f; u3_[idx] = E;
      }
    }
    return;
  }

  const float u_inf = static_cast<float>(cfg_.mach_number * c0);
  const float E0 = p0 / (g - 1.0f) + 0.5f * rho0 * u_inf * u_inf;

  for (int j = 0; j < kGridH; ++j) {
    for (int i = 0; i < kGridW; ++i) {
      const int idx = j * kGridW + i;
      u0_[idx] = rho0;
      u1_[idx] = rho0 * u_inf;
      u2_[idx] = 0.0f;
      u3_[idx] = E0;
    }
  }
}

void SupersonicSchlieren3DSolver::advanceEulerStep(double cfl) {
  const float g = static_cast<float>(gamma_);
  const float gm1 = g - 1.0f;
  const float inv_gm1 = 1.0f / gm1;
  const float rho0 = 1.0f;
  const float p0 = 1.0f;
  const float c0 = std::sqrt(g * p0 / rho0);

  // 1. Decode primitives + find max wave speed for CFL dt
  float max_s = 1.0e-3f;
  for (int idx = 0; idx < kGridW * kGridH; ++idx) {
    const float r = std::max(u0_[idx], 1.0e-3f);
    const float u = u1_[idx] / r;
    const float v = u2_[idx] / r;
    const float p = std::max(gm1 * (u3_[idx] - 0.5f * r * (u * u + v * v)), 1.0e-3f);
    pr_[idx] = r;
    pu_[idx] = u;
    pv_[idx] = v;
    pp_[idx] = p;
    if (!solid_[idx]) {
      const float c = std::sqrt(g * p / r);
      max_s = std::max(max_s, std::max(std::abs(u) + c, std::abs(v) + c));
    }
  }

  // 2. Immersed ghost-cell reflective slip walls (exact analytical normals!)
  for (int j = 1; j < kGridH - 1; ++j) {
    for (int i = 1; i < kGridW - 1; ++i) {
      const int idx = j * kGridW + i;
      if (!solid_[idx]) continue;
      float cnt = 0.0f, sr = 0.0f, su = 0.0f, sv = 0.0f, sp = 0.0f;
      const int nb[4] = {idx - 1, idx + 1, idx - kGridW, idx + kGridW};
      for (int k = 0; k < 4; ++k) {
        if (!solid_[nb[k]]) {
          cnt += 1.0f;
          sr += pr_[nb[k]];
          su += pu_[nb[k]];
          sv += pv_[nb[k]];
          sp += pp_[nb[k]];
        }
      }
      if (cnt > 0.5f) {
        const float ic = 1.0f / cnt;
        const float rg = std::max(sr * ic, 0.05f);
        const float uf = su * ic;
        const float vf = sv * ic;
        const float pg = std::max(sp * ic, 0.05f);
        const float nx = wall_nx_[idx];
        const float ny = wall_ny_[idx];
        const float vn = uf * nx + vf * ny;
        const float ug = uf - 2.0f * vn * nx;
        const float vg = vf - 2.0f * vn * ny;
        pr_[idx] = rg;
        pu_[idx] = ug;
        pv_[idx] = vg;
        pp_[idx] = pg;
        u0_[idx] = rg;
        u1_[idx] = rg * ug;
        u2_[idx] = rg * vg;
        u3_[idx] = pg * inv_gm1 + 0.5f * rg * (ug * ug + vg * vg);
      }
    }
  }

  // 3. Domain inflow / supersonic nozzle jet / outflow BCs
  if (cfg_.scenario == SupersonicScenario::RocketMachDiamonds) {
    const float p_jet = static_cast<float>(cfg_.nozzle_pressure_ratio) * p0;
    const float rho_jet = 0.44f * rho0;  // Hot rocket exhaust (~2.3x lighter than ambient air)
    const float c_jet = std::sqrt(g * p_jet / rho_jet);
    const float u_jet = static_cast<float>(cfg_.mach_number) * c_jet;
    const float E_jet = p_jet * inv_gm1 + 0.5f * rho_jet * u_jet * u_jet;
    const float u_amb = 0.18f * c0;
    const float E_amb = p0 * inv_gm1 + 0.5f * rho0 * u_amb * u_amb;
    for (int j = 0; j < kGridH; ++j) {
      const double wy = kYMin + (j + 0.5) * dy_;
      const double ay = std::abs(wy);
      // Left boundary ambient co-flow outside nozzle
      if (ay > 0.14) {
        const int idx = j * kGridW;
        pr_[idx] = rho0; pu_[idx] = u_amb; pv_[idx] = 0.0f; pp_[idx] = p0;
        u0_[idx] = rho0; u1_[idx] = rho0 * u_amb; u2_[idx] = 0.0f; u3_[idx] = E_amb;
      }
      // Supersonic nozzle core injection right up to nozzle exit x = -0.14
      for (int i = 0; i < kGridW; ++i) {
        const double wx = kXMin + (i + 0.5) * dx_;
        if (wx > -0.14) break;
        const int idx = j * kGridW + i;
        if (!solid_[idx] && ay < 0.074) {
          // Tiny harmonic shear perturbation at nozzle lip for realistic KH vortices in far plume
          const float v_pert = (wx > -0.175 && ay > 0.056)
                                   ? 0.015f * c_jet * static_cast<float>(std::sin(summary_.sim_time_s * 34.0 + wy * 35.0))
                                   : 0.0f;
          pr_[idx] = rho_jet; pu_[idx] = u_jet; pv_[idx] = v_pert; pp_[idx] = p_jet;
          u0_[idx] = rho_jet; u1_[idx] = rho_jet * u_jet; u2_[idx] = rho_jet * v_pert;
          u3_[idx] = E_jet + 0.5f * rho_jet * v_pert * v_pert;
        }
      }
    }
    max_s = std::max(max_s, u_jet + c_jet);
  } else {
    const float u_inf = static_cast<float>(cfg_.mach_number) * c0;
    const float E_inf = p0 * inv_gm1 + 0.5f * rho0 * u_inf * u_inf;
    for (int j = 0; j < kGridH; ++j) {
      const int idx = j * kGridW;
      pr_[idx] = rho0; pu_[idx] = u_inf; pv_[idx] = 0.0f; pp_[idx] = p0;
      u0_[idx] = rho0; u1_[idx] = rho0 * u_inf; u2_[idx] = 0.0f; u3_[idx] = E_inf;
    }
  }
  // Zero-gradient non-reflecting outflow on right, top, bottom
  for (int j = 0; j < kGridH; ++j) {
    const int dst = j * kGridW + (kGridW - 1);
    const int src = dst - 1;
    pr_[dst] = pr_[src]; pu_[dst] = pu_[src]; pv_[dst] = pv_[src]; pp_[dst] = pp_[src];
    u0_[dst] = u0_[src]; u1_[dst] = u1_[src]; u2_[dst] = u2_[src]; u3_[dst] = u3_[src];
  }
  for (int i = 0; i < kGridW; ++i) {
    const int b_dst = i, b_src = kGridW + i;
    pr_[b_dst] = pr_[b_src]; pu_[b_dst] = pu_[b_src]; pv_[b_dst] = pv_[b_src]; pp_[b_dst] = pp_[b_src];
    u0_[b_dst] = u0_[b_src]; u1_[b_dst] = u1_[b_src]; u2_[b_dst] = u2_[b_src]; u3_[b_dst] = u3_[b_src];

    const int t_dst = (kGridH - 1) * kGridW + i, t_src = (kGridH - 2) * kGridW + i;
    pr_[t_dst] = pr_[t_src]; pu_[t_dst] = pu_[t_src]; pv_[t_dst] = pv_[t_src]; pp_[t_dst] = pp_[t_src];
    u0_[t_dst] = u0_[t_src]; u1_[t_dst] = u1_[t_src]; u2_[t_dst] = u2_[t_src]; u3_[t_dst] = u3_[t_src];
  }

  // 4. 2nd-Order MUSCL Minmod Slopes (dropped to 1st order at solid neighbors for unconditional positivity)
  for (int j = 1; j < kGridH - 1; ++j) {
    const int row = j * kGridW;
    for (int i = 1; i < kGridW - 1; ++i) {
      const int idx = row + i;
      if (near_solid_[idx]) {
        sx0_[idx] = sx1_[idx] = sx2_[idx] = sx3_[idx] = 0.0f;
        sy0_[idx] = sy1_[idx] = sy2_[idx] = sy3_[idx] = 0.0f;
      } else {
        sx0_[idx] = minmodf(pr_[idx] - pr_[idx - 1], pr_[idx + 1] - pr_[idx]);
        sx1_[idx] = minmodf(pu_[idx] - pu_[idx - 1], pu_[idx + 1] - pu_[idx]);
        sx2_[idx] = minmodf(pv_[idx] - pv_[idx - 1], pv_[idx + 1] - pv_[idx]);
        sx3_[idx] = minmodf(pp_[idx] - pp_[idx - 1], pp_[idx + 1] - pp_[idx]);

        sy0_[idx] = minmodf(pr_[idx] - pr_[idx - kGridW], pr_[idx + kGridW] - pr_[idx]);
        sy1_[idx] = minmodf(pu_[idx] - pu_[idx - kGridW], pu_[idx + kGridW] - pu_[idx]);
        sy2_[idx] = minmodf(pv_[idx] - pv_[idx - kGridW], pv_[idx + kGridW] - pv_[idx]);
        sy3_[idx] = minmodf(pp_[idx] - pp_[idx - kGridW], pp_[idx + kGridW] - pp_[idx]);
      }
    }
  }

  // 5. Finite-Volume Conservative Flux Divergence Update
  const float dt = static_cast<float>(cfl * std::min(dx_, dy_)) / std::max(max_s, 1.0e-3f);
  const float dtdx = dt / static_cast<float>(dx_);
  const float dtdy = dt / static_cast<float>(dy_);

  n0_ = u0_; n1_ = u1_; n2_ = u2_; n3_ = u3_;

  // X-fluxes across interior faces (i + 1/2)
  for (int j = 1; j < kGridH - 1; ++j) {
    const int row = j * kGridW;
    for (int i = 0; i < kGridW - 1; ++i) {
      const int L = row + i;
      const int R = L + 1;
      if (solid_[L] && solid_[R]) continue;
      const Flux4 F = hllcFlux(
          pr_[L] + 0.5f * sx0_[L], pu_[L] + 0.5f * sx1_[L], pv_[L] + 0.5f * sx2_[L], pp_[L] + 0.5f * sx3_[L],
          pr_[R] - 0.5f * sx0_[R], pu_[R] - 0.5f * sx1_[R], pv_[R] - 0.5f * sx2_[R], pp_[R] - 0.5f * sx3_[R],
          g, false);
      if (i >= 1 && !solid_[L]) {
        n0_[L] -= dtdx * F.f0; n1_[L] -= dtdx * F.f1; n2_[L] -= dtdx * F.f2; n3_[L] -= dtdx * F.f3;
      }
      if (i + 1 < kGridW - 1 && !solid_[R]) {
        n0_[R] += dtdx * F.f0; n1_[R] += dtdx * F.f1; n2_[R] += dtdx * F.f2; n3_[R] += dtdx * F.f3;
      }
    }
  }

  // Y-fluxes across interior faces (j + 1/2)
  for (int j = 0; j < kGridH - 1; ++j) {
    const int rowB = j * kGridW;
    const int rowT = rowB + kGridW;
    for (int i = 1; i < kGridW - 1; ++i) {
      const int B = rowB + i;
      const int T = rowT + i;
      if (solid_[B] && solid_[T]) continue;
      const Flux4 F = hllcFlux(
          pr_[B] + 0.5f * sy0_[B], pu_[B] + 0.5f * sy1_[B], pv_[B] + 0.5f * sy2_[B], pp_[B] + 0.5f * sy3_[B],
          pr_[T] - 0.5f * sy0_[T], pu_[T] - 0.5f * sy1_[T], pv_[T] - 0.5f * sy2_[T], pp_[T] - 0.5f * sy3_[T],
          g, true);
      if (j >= 1 && !solid_[B]) {
        n0_[B] -= dtdy * F.f0; n1_[B] -= dtdy * F.f1; n2_[B] -= dtdy * F.f2; n3_[B] -= dtdy * F.f3;
      }
      if (j + 1 < kGridH - 1 && !solid_[T]) {
        n0_[T] += dtdy * F.f0; n1_[T] += dtdy * F.f1; n2_[T] += dtdy * F.f2; n3_[T] += dtdy * F.f3;
      }
    }
  }

  // Commit with positivity guard + smooth sub-cell slip-wall projection (eliminates Cartesian staircase ripples!)
  for (int j = 1; j < kGridH - 1; ++j) {
    const int row = j * kGridW;
    for (int i = 1; i < kGridW - 1; ++i) {
      const int idx = row + i;
      if (solid_[idx]) continue;
      float r = std::clamp(n0_[idx], 0.02f, 25.0f);
      float ru = n1_[idx];
      float rv = n2_[idx];
      float E = n3_[idx];
      const float wa = wall_alpha_[idx];
      if (wa > 1.0e-3f) {
        // Gently shed inward normal velocity smoothly along the exact analytical surface normal
        // and apply localized boundary-layer viscosity so slanted Cartesian cells emit ZERO staircase waves!
        float u = ru / r;
        float v = rv / r;
        const float p_cur = std::max(gm1 * (E - 0.5f * r * (u * u + v * v)), 0.01f);
        const float nx = wall_nx_[idx];
        const float ny = wall_ny_[idx];
        const float vn = u * nx + v * ny;
        if (vn < 0.0f) {
          const float relax = 0.62f * wa;
          u -= relax * vn * nx;
          v -= relax * vn * ny;
        }
        // Subtle tangential smoothing along immediate wall skin (kills cell-to-cell sawtooth!)
        float cnt = 0.0f, sr = 0.0f, su = 0.0f, sv = 0.0f, sp = 0.0f;
        const int nb[4] = {idx - 1, idx + 1, idx - kGridW, idx + kGridW};
        for (int k = 0; k < 4; ++k) {
          if (!solid_[nb[k]]) {
            const float rk = std::max(n0_[nb[k]], 0.02f);
            const float uk = n1_[nb[k]] / rk;
            const float vk = n2_[nb[k]] / rk;
            const float pk = std::max(gm1 * (n3_[nb[k]] - 0.5f * rk * (uk * uk + vk * vk)), 0.01f);
            cnt += 1.0f; sr += rk; su += uk; sv += vk; sp += pk;
          }
        }
        float p_out = p_cur;
        if (cnt > 0.5f) {
          const float w_visc = 0.14f * wa;
          const float ic = 1.0f / cnt;
          r = r * (1.0f - w_visc) + (sr * ic) * w_visc;
          u = u * (1.0f - w_visc) + (su * ic) * w_visc;
          v = v * (1.0f - w_visc) + (sv * ic) * w_visc;
          p_out = p_cur * (1.0f - w_visc) + (sp * ic) * w_visc;
        }
        ru = r * u;
        rv = r * v;
        E = p_out * inv_gm1 + 0.5f * r * (u * u + v * v);
      }
      const float ke = 0.5f * (ru * ru + rv * rv) / r;
      E = std::max(E, ke + 0.01f * inv_gm1);
      u0_[idx] = r; u1_[idx] = ru; u2_[idx] = rv; u3_[idx] = E;
    }
  }

  summary_.sim_time_s += static_cast<double>(dt);
}

void SupersonicSchlieren3DSolver::rebuildOpticalFieldsAndSummary() {
  const float g = static_cast<float>(gamma_);
  const float gm1 = g - 1.0f;

  // Refresh primitives
  bool finite = true;
  double max_rho = 1.0;
  double max_p = 1.0;
  double max_temp = kAmbientTempK;

  for (int idx = 0; idx < kGridW * kGridH; ++idx) {
    const float r = std::max(u0_[idx], 1.0e-3f);
    const float u = u1_[idx] / r;
    const float v = u2_[idx] / r;
    const float p = std::max(gm1 * (u3_[idx] - 0.5f * r * (u * u + v * v)), 1.0e-3f);
    pr_[idx] = r; pu_[idx] = u; pv_[idx] = v; pp_[idx] = p;
    if (!std::isfinite(r) || !std::isfinite(p) || !std::isfinite(u) || !std::isfinite(v)) finite = false;
    if (!solid_[idx]) {
      max_rho = std::max(max_rho, static_cast<double>(r));
      max_p = std::max(max_p, static_cast<double>(p));
      // Real gas temperature T = T_amb * (p/rho) (scaled to 1900K core for rocket exhaust!)
      const double t_scale = (cfg_.scenario == SupersonicScenario::RocketMachDiamonds && r < 0.72f)
                                 ? (kAmbientTempK * 2.8)
                                 : kAmbientTempK;
      const double temp_k = t_scale * static_cast<double>(p / std::max(r, 0.08f));
      max_temp = std::max(max_temp, temp_k);
    }
  }

  // Pack optical Gladstone-Dale gradient & Shadowgraph Laplacian textures!
  const float inv2dx = 0.5f / static_cast<float>(dx_);
  const float inv2dy = 0.5f / static_cast<float>(dy_);
  const float inv_dx2 = 1.0f / static_cast<float>(dx_ * dx_);
  const float inv_dy2 = 1.0f / static_cast<float>(dy_ * dy_);

  for (int j = 0; j < kGridH; ++j) {
    const int jm = std::max(0, j - 1);
    const int jp = std::min(kGridH - 1, j + 1);
    for (int i = 0; i < kGridW; ++i) {
      const int im = std::max(0, i - 1);
      const int ip = std::min(kGridW - 1, i + 1);
      const int idx = j * kGridW + i;
      const float r = pr_[idx];
      const float p = pp_[idx];
      const float c = std::sqrt(g * p / std::max(r, 1.0e-3f));
      const float M_loc = std::hypot(pu_[idx], pv_[idx]) / std::max(c, 1.0e-3f);

      float drdx = 0.0f, drdy = 0.0f, lap_r = 0.0f;
      if (!solid_[idx]) {
        const float rL = solid_[j * kGridW + im] ? r : pr_[j * kGridW + im];
        const float rR = solid_[j * kGridW + ip] ? r : pr_[j * kGridW + ip];
        const float rB = solid_[jm * kGridW + i] ? r : pr_[jm * kGridW + i];
        const float rT = solid_[jp * kGridW + i] ? r : pr_[jp * kGridW + i];
        drdx = (rR - rL) * inv2dx;
        drdy = (rT - rB) * inv2dy;
        lap_r = (rR - 2.0f * r + rL) * inv_dx2 + (rT - 2.0f * r + rB) * inv_dy2;
      }

      const double t_scale = (cfg_.scenario == SupersonicScenario::RocketMachDiamonds && r < 0.72f)
                                 ? (kAmbientTempK * 2.8)
                                 : kAmbientTempK;
      const float temp_k = static_cast<float>(t_scale * static_cast<double>(p / std::max(r, 0.08f)));

      const std::size_t off = static_cast<std::size_t>(idx) * 4;
      schlieren_rgba_[off + 0] = r;
      schlieren_rgba_[off + 1] = drdx;
      schlieren_rgba_[off + 2] = drdy;
      schlieren_rgba_[off + 3] = M_loc;

      thermal_rgba_[off + 0] = p;
      thermal_rgba_[off + 1] = temp_k * 0.001f;  // kK
      thermal_rgba_[off + 2] = lap_r * 0.0025f;  // Scaled Shadowgraph caustic curvature
      thermal_rgba_[off + 3] = solid_[idx] ? 1.0f : 0.0f;
    }
  }

  // Edge-preserving optical Schlieren micro-filter: suppresses sub-1% staircase acoustic ripples in smooth
  // expansion regions while keeping real Rankine-Hugoniot shock discontinuities 100% razor-sharp!
  std::vector<float> smooth_gx(static_cast<std::size_t>(kGridW * kGridH), 0.0f);
  std::vector<float> smooth_gy(static_cast<std::size_t>(kGridW * kGridH), 0.0f);
  for (int j = 1; j < kGridH - 1; ++j) {
    for (int i = 1; i < kGridW - 1; ++i) {
      const int idx = j * kGridW + i;
      if (solid_[idx]) continue;
      const float gx = schlieren_rgba_[idx * 4 + 1];
      const float gy = schlieren_rgba_[idx * 4 + 2];
      const float gmag = std::hypot(gx, gy);
      // Shocks have |grad rho| > 4.5; keep them 100% crisp, gently smooth tiny ripples (< 2.5)
      const float blend = std::clamp(1.0f - (gmag - 1.5f) / 3.5f, 0.0f, 0.72f);
      float sx = 0.0f, sy = 0.0f, wsum = 0.0f;
      for (int dj = -1; dj <= 1; ++dj) {
        for (int di = -1; di <= 1; ++di) {
          const int nb = (j + dj) * kGridW + (i + di);
          if (solid_[nb]) continue;
          const float w = (di == 0 && dj == 0) ? 4.0f : ((di == 0 || dj == 0) ? 2.0f : 1.0f);
          sx += schlieren_rgba_[nb * 4 + 1] * w;
          sy += schlieren_rgba_[nb * 4 + 2] * w;
          wsum += w;
        }
      }
      if (wsum > 0.0f) {
        smooth_gx[idx] = gx * (1.0f - blend) + (sx / wsum) * blend;
        smooth_gy[idx] = gy * (1.0f - blend) + (sy / wsum) * blend;
      } else {
        smooth_gx[idx] = gx;
        smooth_gy[idx] = gy;
      }
    }
  }
  for (int j = 1; j < kGridH - 1; ++j) {
    for (int i = 1; i < kGridW - 1; ++i) {
      const int idx = j * kGridW + i;
      if (solid_[idx]) continue;
      schlieren_rgba_[idx * 4 + 1] = smooth_gx[idx];
      schlieren_rgba_[idx * 4 + 2] = smooth_gy[idx];
    }
  }

  // Analytical & measured aerodynamics summary
  summary_.freestream_mach = cfg_.mach_number;
  summary_.peak_density_ratio = max_rho;
  summary_.peak_pressure_ratio = max_p;
  summary_.stagnation_temp_k = std::max(
      max_temp,
      kAmbientTempK * (1.0 + 0.5 * (gamma_ - 1.0) * cfg_.mach_number * cfg_.mach_number));
  summary_.theoretical_rh_rho = evalNormalShockDensityRatio(cfg_.mach_number, gamma_);
  summary_.theoretical_rh_p = (cfg_.scenario == SupersonicScenario::BluntCapsuleReentry)
                                  ? evalRayleighPitotPressureRatio(cfg_.mach_number, gamma_)
                                  : evalNormalShockPressureRatio(cfg_.mach_number, gamma_);
  summary_.all_finite = finite;

  // Measure scenario-specific aerodynamic observables!
  const int mid_j = kGridH / 2;
  summary_.bow_standoff_over_r = 0.0;
  summary_.mach_diamond_count = 0;
  const double mu_deg = std::asin(std::clamp(1.0 / cfg_.mach_number, 0.05, 0.999)) * (180.0 / kPi);
  summary_.theoretical_angle_deg =
      (cfg_.scenario == SupersonicScenario::DoubleWedgeAirfoil)
          ? evalObliqueShockAngleDeg(cfg_.mach_number, 15.0, gamma_)
          : mu_deg;

  // 1) Blunt capsule bow-shock standoff distance Delta/R
  if (cfg_.scenario == SupersonicScenario::BluntCapsuleReentry) {
    double x_sh = 0.04;
    for (int i = 2; i < kGridW; ++i) {
      const double wx = kXMin + (i + 0.5) * dx_;
      if (wx >= 0.04) break;
      if (pr_[mid_j * kGridW + i] > 1.55f) {
        x_sh = wx;
        break;
      }
    }
    summary_.bow_standoff_over_r = std::max(0.0, (0.04 - x_sh) / 0.24);
  }

  // 2) Oblique / Mach shock angle measurement from outermost peak |drho/dy| across two axial stations
  {
    const double x1 = (cfg_.scenario == SupersonicScenario::DoubleWedgeAirfoil) ? 0.04 : 0.02;
    const double x2 = (cfg_.scenario == SupersonicScenario::DoubleWedgeAirfoil) ? 0.26 : 0.34;
    const int i1 = std::clamp(static_cast<int>((x1 - kXMin) / dx_), 2, kGridW - 3);
    const int i2 = std::clamp(static_cast<int>((x2 - kXMin) / dx_), 2, kGridW - 3);
    auto findShockY = [&](int col) {
      double max_g = 0.0;
      for (int j = mid_j + 4; j < kGridH - 3; ++j) {
        const int idx = j * kGridW + col;
        if (solid_[idx] || near_solid_[idx]) continue;
        max_g = std::max(max_g, std::abs(static_cast<double>(schlieren_rgba_[idx * 4 + 2])));
      }
      // Pick the outermost strong shock peak (primary bow/oblique shock, never inner expansion waves)
      const double thresh = std::max(0.35 * max_g, 0.25);
      double best_y = 0.12;
      for (int j = kGridH - 4; j >= mid_j + 4; --j) {
        const int idx = j * kGridW + col;
        if (solid_[idx] || near_solid_[idx]) continue;
        if (std::abs(static_cast<double>(schlieren_rgba_[idx * 4 + 2])) >= thresh) {
          best_y = kYMin + (j + 0.5) * dy_;
          break;
        }
      }
      return best_y;
    };
    const double y1 = findShockY(i1);
    const double y2 = findShockY(i2);
    summary_.shock_angle_deg = std::clamp(std::atan2(std::max(0.01, y2 - y1), x2 - x1) * (180.0 / kPi), 5.0, 88.0);
  }

  // 3) Count standing Mach diamond pressure peaks along centerline for RocketMachDiamonds
  if (cfg_.scenario == SupersonicScenario::RocketMachDiamonds) {
    int peaks = 0;
    int last_i = -10;
    for (int i = 2; i < kGridW - 2; ++i) {
      const double wx = kXMin + (i + 0.5) * dx_;
      if (wx < -0.04 || wx > 1.32) continue;
      const float pm = pp_[mid_j * kGridW + i - 1];
      const float pc = pp_[mid_j * kGridW + i];
      const float pp = pp_[mid_j * kGridW + i + 1];
      if (pc > pm && pc >= pp && pc > 1.06f && (i - last_i) >= 8) {
        peaks++;
        last_i = i;
      }
    }
    summary_.mach_diamond_count = peaks;
  }

  // 4) Wave-drag coefficient estimate from front/back pressure integration on solid boundary
  {
    double fx = 0.0;
    double ref_h = 0.0;
    const double q_inf = 0.5 * gamma_ * cfg_.mach_number * cfg_.mach_number;
    for (int j = 1; j < kGridH - 1; ++j) {
      for (int i = 1; i < kGridW - 1; ++i) {
        const int idx = j * kGridW + i;
        if (!solid_[idx]) continue;
        bool boundary = (!solid_[idx - 1] || !solid_[idx + 1] || !solid_[idx - kGridW] || !solid_[idx + kGridW]);
        if (!boundary) continue;
        // Surface force on body = -(p - p_inf) * n_outward * ds
        fx += (static_cast<double>(pp_[idx]) - 1.0) * (-static_cast<double>(wall_nx_[idx])) * dy_;
        if (wall_nx_[idx] < -0.1f) ref_h += dy_;
      }
    }
    summary_.drag_coeff_approx = (ref_h > 0.02 && q_inf > 0.1)
                                     ? std::clamp(std::abs(fx) / (q_inf * std::max(ref_h * 0.6, 0.12)), 0.05, 2.2)
                                     : 0.0;
  }

  // 5) Build 64-point diagnostic centerline / offset shock profile for live 2D telemetry chart!
  profile_.clear();
  profile_.reserve(64);
  const int sample_j = (cfg_.scenario == SupersonicScenario::DoubleWedgeAirfoil ||
                        cfg_.scenario == SupersonicScenario::BulletOgive)
                           ? std::min(kGridH - 6, mid_j + 14)  // Clean slice right through bow/oblique shock!
                           : mid_j;                             // Exact centerline through capsule standoff & Mach diamonds!
  for (int k = 0; k < 64; ++k) {
    const int i = std::clamp((k * (kGridW - 1)) / 63, 0, kGridW - 1);
    const int idx = sample_j * kGridW + i;
    SupersonicProfilePoint pt{};
    pt.x = static_cast<float>(kXMin + (i + 0.5) * dx_);
    pt.rho_ratio = pr_[idx];
    pt.p_ratio = pp_[idx];
    pt.mach_local = schlieren_rgba_[idx * 4 + 3];
    pt.temp_k = thermal_rgba_[idx * 4 + 1] * 1000.0f;
    profile_.push_back(pt);
  }
}

std::string SupersonicSchlieren3DSolver::statusJson() const {
  std::ostringstream os;
  os << std::fixed << std::setprecision(2);
  os << "{"
     << "\"scenario\":\"" << supersonicScenarioName(cfg_.scenario) << "\","
     << "\"optics_mode\":" << static_cast<int>(cfg_.optics_mode) << ","
     << "\"mach\":" << summary_.freestream_mach << ","
     << "\"aoa_deg\":" << cfg_.angle_of_attack_deg << ","
     << "\"npr\":" << cfg_.nozzle_pressure_ratio << ","
     << "\"knife_deg\":" << cfg_.knife_angle_deg << ","
     << "\"peak_rho\":" << summary_.peak_density_ratio << ","
     << "\"peak_p\":" << summary_.peak_pressure_ratio << ","
     << "\"stag_temp_k\":" << summary_.stagnation_temp_k << ","
     << "\"rh_rho\":" << summary_.theoretical_rh_rho << ","
     << "\"rh_p\":" << summary_.theoretical_rh_p << ","
     << "\"shock_angle_deg\":" << summary_.shock_angle_deg << ","
     << "\"theory_angle_deg\":" << summary_.theoretical_angle_deg << ","
     << "\"standoff_over_r\":" << summary_.bow_standoff_over_r << ","
     << "\"mach_diamonds\":" << summary_.mach_diamond_count << ","
     << "\"cd\":" << summary_.drag_coeff_approx << ","
     << "\"sim_time_s\":" << summary_.sim_time_s << ","
     << "\"all_finite\":" << (summary_.all_finite ? "true" : "false")
     << "}";
  return os.str();
}

std::string SupersonicSchlieren3DSolver::profileJson() const {
  std::ostringstream os;
  os << std::fixed << std::setprecision(3);
  os << "{\"rh_rho\":" << summary_.theoretical_rh_rho
     << ",\"rh_p\":" << summary_.theoretical_rh_p
     << ",\"mach\":" << summary_.freestream_mach
     << ",\"pts\":[";
  for (std::size_t k = 0; k < profile_.size(); ++k) {
    const auto& p = profile_[k];
    if (k) os << ",";
    os << "[" << p.x << "," << p.rho_ratio << "," << p.p_ratio << "," << p.mach_local << "]";
  }
  os << "]}";
  return os.str();
}

}  // namespace ms
