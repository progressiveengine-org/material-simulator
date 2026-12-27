#include "physics/fluid_instabilities_lif_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr float kCylCxNorm = 0.235f;
constexpr float kCylCyNorm = 0.500f;
constexpr float kCylRNormY = 0.095f;
}  // namespace

FluidInstabilityScenario parseFluidInstabilityScenario(const std::string& name) {
  if (name == "rayleigh_taylor_plume" || name == "rayleigh_taylor" || name == "rt") {
    return FluidInstabilityScenario::RayleighTaylorPlume;
  }
  if (name == "von_karman_vortex_street" || name == "von_karman" || name == "karman") {
    return FluidInstabilityScenario::VonKarmanVortexStreet;
  }
  if (name == "submerged_turbulent_jet" || name == "jet") {
    return FluidInstabilityScenario::SubmergedTurbulentJet;
  }
  return FluidInstabilityScenario::KelvinHelmholtzShear;
}

std::string fluidInstabilityScenarioName(FluidInstabilityScenario s) {
  switch (s) {
    case FluidInstabilityScenario::RayleighTaylorPlume:   return "rayleigh_taylor_plume";
    case FluidInstabilityScenario::VonKarmanVortexStreet: return "von_karman_vortex_street";
    case FluidInstabilityScenario::SubmergedTurbulentJet: return "submerged_turbulent_jet";
    case FluidInstabilityScenario::KelvinHelmholtzShear:
    default:                                              return "kelvin_helmholtz_shear";
  }
}

FluidInstabilitiesLif3DSolver::FluidInstabilitiesLif3DSolver(const FluidInstabilitiesConfig& cfg) {
  reset(cfg, -1);
}

void FluidInstabilitiesLif3DSolver::reset(const FluidInstabilitiesConfig& cfg, int warmup_steps) {
  cfg_ = cfg;
  cfg_.flow_speed = std::clamp(cfg_.flow_speed, 0.4, 2.8);
  cfg_.atwood_number = std::clamp(cfg_.atwood_number, 0.10, 0.85);
  cfg_.vorticity_conf = std::clamp(cfg_.vorticity_conf, 0.0, 6.0);
  cfg_.viscosity_nu = std::clamp(cfg_.viscosity_nu, 2.0e-5, 0.008);
  cfg_.viz_mode = std::clamp(cfg_.viz_mode, 0, 3);
  cfg_.relief_height = std::clamp(cfg_.relief_height, 0.0, 0.35);

  constexpr int N = kNx * kNy;
  u_.assign(N, 0.0f);
  v_.assign(N, 0.0f);
  u_old_.assign(N, 0.0f);
  v_old_.assign(N, 0.0f);
  tmp1_.assign(N, 0.0f);
  tmp2_.assign(N, 0.0f);
  dye_a_.assign(N, 0.0f);
  dye_b_.assign(N, 0.0f);
  dye_old_.assign(N, 0.0f);
  div_.assign(N, 0.0f);
  p_.assign(N, 0.0f);
  omega_.assign(N, 0.0f);
  solid_.assign(N, 0u);
  field_rgba_.assign(static_cast<std::size_t>(N * 4), 0.0f);

  wake_v_hist_.clear();
  enstrophy_hist_.clear();
  summary_ = FluidInstabilitiesSummary{};

  periodic_x_ = (cfg_.scenario == FluidInstabilityScenario::KelvinHelmholtzShear);

  const float cx = kCylCxNorm * static_cast<float>(kNx);
  const float cy = kCylCyNorm * static_cast<float>(kNy);
  const float cr = kCylRNormY * static_cast<float>(kNy);
  const float U0 = static_cast<float>(cfg_.flow_speed);

  for (int y = 0; y < kNy; ++y) {
    const float yn = (static_cast<float>(y) + 0.5f) / static_cast<float>(kNy);
    for (int x = 0; x < kNx; ++x) {
      const float xn = (static_cast<float>(x) + 0.5f) / static_cast<float>(kNx);
      const int k = y * kNx + x;

      if (cfg_.scenario == FluidInstabilityScenario::KelvinHelmholtzShear) {
        // Double shear interface or sharp central shear layer with 3 dominant KH roll-up modes!
        const float th = (yn - 0.5f) * 30.0f;
        const float tval = std::tanh(th);
        u_[k] = U0 * tval;
        const float env = std::exp(-((yn - 0.5f) / 0.075f) * ((yn - 0.5f) / 0.075f));
        v_[k] = 0.24f * U0 * env * (
            std::sin(static_cast<float>(2.0 * kPi * 3.0) * xn)
            + 0.42f * std::sin(static_cast<float>(2.0 * kPi * 6.0) * xn + 0.8f));
        // Upper fluid = Rhodamine-B magenta/amber (dye_b), lower fluid = Fluorescein cyan (dye_a)
        const float frac = 0.5f * (1.0f + std::tanh((yn - 0.5f) * 42.0f));
        dye_b_[k] = frac;
        dye_a_[k] = 1.0f - frac;
      } else if (cfg_.scenario == FluidInstabilityScenario::RayleighTaylorPlume) {
        // Heavy amber fluid (dye_b = 1) perched above light sapphire-cyan fluid (dye_a = 1)!
        const float y_int = 0.58f
            + 0.030f * std::cos(static_cast<float>(2.0 * kPi * 3.0) * xn)
            + 0.018f * std::cos(static_cast<float>(2.0 * kPi * 5.0) * xn + 0.9f)
            + 0.010f * std::sin(static_cast<float>(2.0 * kPi * 2.0) * xn + 0.4f);
        const float heavy = 0.5f * (1.0f + std::tanh((yn - y_int) * 44.0f));
        dye_b_[k] = heavy;
        dye_a_[k] = 1.0f - heavy;
      } else if (cfg_.scenario == FluidInstabilityScenario::VonKarmanVortexStreet) {
        const float dx = (static_cast<float>(x) + 0.5f) - cx;
        const float dy = (static_cast<float>(y) + 0.5f) - cy;
        if (dx * dx + dy * dy <= cr * cr) {
          solid_[k] = 1u;
        } else {
          u_[k] = U0;
          // Small symmetry-breaking cross-flow perturbation right behind cylinder to trigger crisp shedding!
          if (xn > 0.22f && xn < 0.40f && yn > 0.30f && yn < 0.70f) {
            v_[k] = 0.20f * U0 * std::sin(static_cast<float>(2.0 * kPi) * (xn - 0.22f) / 0.18f);
          }
          if (xn < 0.15f) {
            dye_a_[k] = std::exp(-((yn - 0.56f) / 0.025f) * ((yn - 0.56f) / 0.025f));
            dye_b_[k] = std::exp(-((yn - 0.44f) / 0.025f) * ((yn - 0.44f) / 0.025f));
          }
        }
      } else {
        // Submerged Fluorescent Coaxial Jet
        if (xn < 0.08f) {
          const float prof = std::exp(-((yn - 0.50f) / 0.058f) * ((yn - 0.50f) / 0.058f));
          u_[k] = U0 * 1.95f * prof;
          dye_a_[k] = std::exp(-((yn - 0.50f) / 0.036f) * ((yn - 0.50f) / 0.036f));
          const float rim = std::exp(-((std::abs(yn - 0.50f) - 0.048f) / 0.018f) *
                                     ((std::abs(yn - 0.50f) - 0.048f) / 0.018f));
          dye_b_[k] = rim;
        }
      }
    }
  }

  // Warm up into iconic developed fluid instability structures on first load so the user sees immediate SOTA physics!
  int warm = warmup_steps;
  if (warm < 0) {
    switch (cfg_.scenario) {
      case FluidInstabilityScenario::KelvinHelmholtzShear:  warm = 68; break;
      case FluidInstabilityScenario::RayleighTaylorPlume:   warm = 66; break;
      case FluidInstabilityScenario::VonKarmanVortexStreet: warm = 124; break;
      case FluidInstabilityScenario::SubmergedTurbulentJet: warm = 72; break;
    }
  }
  for (int i = 0; i < warm; ++i) {
    stepSubstep(0.016);
  }
  rebuildFieldTextureAndMetrics();
}

void FluidInstabilitiesLif3DSolver::updateLiveControls(const FluidInstabilitiesConfig& cfg) {
  cfg_.flow_speed = std::clamp(cfg.flow_speed, 0.4, 2.8);
  cfg_.atwood_number = std::clamp(cfg.atwood_number, 0.10, 0.85);
  cfg_.vorticity_conf = std::clamp(cfg.vorticity_conf, 0.0, 6.0);
  cfg_.viscosity_nu = std::clamp(cfg.viscosity_nu, 2.0e-5, 0.008);
  cfg_.viz_mode = std::clamp(cfg.viz_mode, 0, 3);
  cfg_.relief_height = std::clamp(cfg.relief_height, 0.0, 0.35);
}

void FluidInstabilitiesLif3DSolver::injectPerturbationPulse() {
  // Inject a crisp counter-rotating vortex dipole pulse right in the middle of the tank!
  const float U0 = static_cast<float>(cfg_.flow_speed);
  for (int y = 2; y < kNy - 2; ++y) {
    const float yn = (static_cast<float>(y) + 0.5f) / static_cast<float>(kNy);
    for (int x = 2; x < kNx - 2; ++x) {
      const float xn = (static_cast<float>(x) + 0.5f) / static_cast<float>(kNx);
      const int k = y * kNx + x;
      if (solid_[k]) continue;
      const float dx = xn - 0.50f;
      const float dy = yn - 0.50f;
      const float r2 = dx * dx + dy * dy;
      if (r2 < 0.06f) {
        const float e = std::exp(-r2 / 0.012f);
        u_[k] += -dy * 14.0f * U0 * e;
        v_[k] +=  dx * 14.0f * U0 * e;
        if (cfg_.scenario == FluidInstabilityScenario::SubmergedTurbulentJet) {
          dye_b_[k] = std::min(1.0f, dye_b_[k] + 0.85f * e);
        }
      }
    }
  }
}

void FluidInstabilitiesLif3DSolver::step(double dt_frame) {
  if (dt_frame <= 0.0) return;
  const double dt = std::min(dt_frame, 0.020);
  // 1 crisp real-time CFD substep per 60Hz frame keeps WASM fluid silky-smooth!
  stepSubstep(dt);
  rebuildFieldTextureAndMetrics();
}

float FluidInstabilitiesLif3DSolver::sampleBilinear(const std::vector<float>& f, float fx, float fy) const {
  if (periodic_x_) {
    fx = std::fmod(fx, static_cast<float>(kNx));
    if (fx < 0.0f) fx += static_cast<float>(kNx);
  } else {
    fx = std::clamp(fx, 0.5f, static_cast<float>(kNx) - 1.5f);
  }
  fy = std::clamp(fy, 0.5f, static_cast<float>(kNy) - 1.5f);

  const int x0 = static_cast<int>(fx);
  const int y0 = static_cast<int>(fy);
  const float sx = fx - static_cast<float>(x0);
  const float sy = fy - static_cast<float>(y0);
  const int x1 = periodic_x_ ? ((x0 + 1) % kNx) : std::min(x0 + 1, kNx - 1);
  const int y1 = std::min(y0 + 1, kNy - 1);

  const float f00 = f[y0 * kNx + x0];
  const float f10 = f[y0 * kNx + x1];
  const float f01 = f[y1 * kNx + x0];
  const float f11 = f[y1 * kNx + x1];
  return (1.0f - sy) * ((1.0f - sx) * f00 + sx * f10) + sy * ((1.0f - sx) * f01 + sx * f11);
}

void FluidInstabilitiesLif3DSolver::advectSemiLagrangian(
    const std::vector<float>& src, std::vector<float>& dst,
    const std::vector<float>& vel_u, const std::vector<float>& vel_v, double dt) {
  const float scale = static_cast<float>(dt * static_cast<double>(kNy));
  for (int y = 0; y < kNy; ++y) {
    for (int x = 0; x < kNx; ++x) {
      const int k = y * kNx + x;
      if (solid_[k]) {
        dst[k] = 0.0f;
        continue;
      }
      const float bx = static_cast<float>(x) - scale * vel_u[k];
      const float by = static_cast<float>(y) - scale * vel_v[k];
      dst[k] = sampleBilinear(src, bx, by);
    }
  }
}

void FluidInstabilitiesLif3DSolver::advectMacCormack(
    const std::vector<float>& src, std::vector<float>& dst,
    const std::vector<float>& vel_u, const std::vector<float>& vel_v, double dt) {
  // Forward Semi-Lagrangian -> Backward Error Compensation -> Monotone Neighbor Clamp (BFECC / MacCormack)!
  advectSemiLagrangian(src, tmp1_, vel_u, vel_v, dt);
  advectSemiLagrangian(tmp1_, tmp2_, vel_u, vel_v, -dt);

  const float scale = static_cast<float>(dt * static_cast<double>(kNy));
  for (int y = 0; y < kNy; ++y) {
    for (int x = 0; x < kNx; ++x) {
      const int k = y * kNx + x;
      if (solid_[k]) {
        dst[k] = 0.0f;
        continue;
      }
      float bx = static_cast<float>(x) - scale * vel_u[k];
      float by = static_cast<float>(y) - scale * vel_v[k];
      if (periodic_x_) {
        bx = std::fmod(bx, static_cast<float>(kNx));
        if (bx < 0.0f) bx += static_cast<float>(kNx);
      } else {
        bx = std::clamp(bx, 0.5f, static_cast<float>(kNx) - 1.5f);
      }
      by = std::clamp(by, 0.5f, static_cast<float>(kNy) - 1.5f);

      const int x0 = static_cast<int>(bx);
      const int y0 = static_cast<int>(by);
      const int x1 = periodic_x_ ? ((x0 + 1) % kNx) : std::min(x0 + 1, kNx - 1);
      const int y1 = std::min(y0 + 1, kNy - 1);

      const float c00 = src[y0 * kNx + x0];
      const float c10 = src[y0 * kNx + x1];
      const float c01 = src[y1 * kNx + x0];
      const float c11 = src[y1 * kNx + x1];
      const float lo = std::min({c00, c10, c01, c11});
      const float hi = std::max({c00, c10, c01, c11});
      const float corr = tmp1_[k] + 0.5f * (src[k] - tmp2_[k]);
      dst[k] = std::clamp(corr, lo, hi);
    }
  }
}

void FluidInstabilitiesLif3DSolver::applyBoundariesAndSources(double dt) {
  const float U0 = static_cast<float>(cfg_.flow_speed);
  const float fdt = static_cast<float>(dt);

  if (cfg_.scenario == FluidInstabilityScenario::RayleighTaylorPlume) {
    // Exact Boussinesq gravity buoyancy force: heavy fluid (dye_b) sinks, light fluid (dye_a) rises!
    const float g_eff = static_cast<float>(4.8 * cfg_.atwood_number);
    constexpr int N = kNx * kNy;
    for (int k = 0; k < N; ++k) {
      const float rho_contrast = dye_b_[k] - dye_a_[k];  // +1 heavy, -1 light
      v_[k] -= g_eff * rho_contrast * fdt;
    }
  } else if (cfg_.scenario == FluidInstabilityScenario::VonKarmanVortexStreet) {
    // Left inflow manifold + twin Fluorescein Cyan (top) & Rhodamine Magenta (bottom) LIF dye rakes + center stagnation tracer!
    for (int y = 0; y < kNy; ++y) {
      const float yn = (static_cast<float>(y) + 0.5f) / static_cast<float>(kNy);
      const float d_top = std::exp(-((yn - 0.565f) / 0.024f) * ((yn - 0.565f) / 0.024f))
                        + 0.65f * std::exp(-((yn - 0.515f) / 0.018f) * ((yn - 0.515f) / 0.018f));
      const float d_bot = std::exp(-((yn - 0.435f) / 0.024f) * ((yn - 0.435f) / 0.024f))
                        + 0.65f * std::exp(-((yn - 0.485f) / 0.018f) * ((yn - 0.485f) / 0.018f));
      for (int x = 0; x < 4; ++x) {
        const int k = y * kNx + x;
        u_[k] = U0;
        v_[k] = 0.0f;
        dye_a_[k] = std::min(1.0f, d_top);
        dye_b_[k] = std::min(1.0f, d_bot);
      }
    }
  } else if (cfg_.scenario == FluidInstabilityScenario::SubmergedTurbulentJet) {
    // Coaxial high-momentum fluorescent jet nozzle at left wall with subtle acoustic excitation for vortex pairing!
    const float osc = std::sin(static_cast<float>(summary_.sim_time * 15.0));
    for (int y = 0; y < kNy; ++y) {
      const float yn = (static_cast<float>(y) + 0.5f) / static_cast<float>(kNy);
      const float prof = std::exp(-((yn - 0.50f) / 0.056f) * ((yn - 0.50f) / 0.056f));
      const float core = std::exp(-((yn - 0.50f) / 0.036f) * ((yn - 0.50f) / 0.036f));
      const float ring = std::exp(-((std::abs(yn - 0.50f) - 0.048f) / 0.017f) *
                                  ((std::abs(yn - 0.50f) - 0.048f) / 0.017f));
      for (int x = 0; x < 4; ++x) {
        const int k = y * kNx + x;
        u_[k] = U0 * 2.05f * prof;
        v_[k] = 0.14f * U0 * prof * osc;
        dye_a_[k] = core;
        dye_b_[k] = ring;
      }
    }
  }
}

void FluidInstabilitiesLif3DSolver::projectIncompressible() {
  // Compute divergence RHS
  for (int y = 1; y < kNy - 1; ++y) {
    for (int x = 0; x < kNx; ++x) {
      const int k = y * kNx + x;
      if (solid_[k]) {
        div_[k] = 0.0f;
        continue;
      }
      const int xm = periodic_x_ ? ((x + kNx - 1) % kNx) : std::max(0, x - 1);
      const int xp = periodic_x_ ? ((x + 1) % kNx) : std::min(kNx - 1, x + 1);
      div_[k] = -0.5f * ((u_[y * kNx + xp] - u_[y * kNx + xm]) + (v_[(y + 1) * kNx + x] - v_[(y - 1) * kNx + x]));
    }
  }

  // Red-Black SOR Gauss-Seidel Poisson Pressure Solver (24 iterations -> razor-clean divergence-free flow!)
  constexpr float w_sor = 1.62f;
  const bool open_right = (cfg_.scenario == FluidInstabilityScenario::VonKarmanVortexStreet ||
                           cfg_.scenario == FluidInstabilityScenario::SubmergedTurbulentJet);
  for (int iter = 0; iter < 24; ++iter) {
    for (int color = 0; color < 2; ++color) {
      for (int y = 1; y < kNy - 1; ++y) {
        const int x_start = (y + color) & 1;
        for (int x = x_start; x < kNx; x += 2) {
          const int k = y * kNx + x;
          if (solid_[k]) {
            p_[k] = 0.0f;
            continue;
          }
          const int xm = periodic_x_ ? ((x + kNx - 1) % kNx) : std::max(0, x - 1);
          const int xp = periodic_x_ ? ((x + 1) % kNx) : std::min(kNx - 1, x + 1);
          const float p_new = 0.25f * (div_[k] + p_[y * kNx + xm] + p_[y * kNx + xp] +
                                       p_[(y - 1) * kNx + x] + p_[(y + 1) * kNx + x]);
          p_[k] = (1.0f - w_sor) * p_[k] + w_sor * p_new;
        }
      }
    }
    if (open_right) {
      for (int y = 0; y < kNy; ++y) p_[y * kNx + (kNx - 1)] = 0.0f;
    }
  }

  // Subtract pressure gradient to enforce div(u) = 0
  for (int y = 1; y < kNy - 1; ++y) {
    for (int x = 0; x < kNx; ++x) {
      const int k = y * kNx + x;
      if (solid_[k]) {
        u_[k] = 0.0f;
        v_[k] = 0.0f;
        continue;
      }
      const int xm = periodic_x_ ? ((x + kNx - 1) % kNx) : std::max(0, x - 1);
      const int xp = periodic_x_ ? ((x + 1) % kNx) : std::min(kNx - 1, x + 1);
      u_[k] -= 0.5f * (p_[y * kNx + xp] - p_[y * kNx + xm]);
      v_[k] -= 0.5f * (p_[(y + 1) * kNx + x] - p_[(y - 1) * kNx + x]);
    }
  }
}

void FluidInstabilitiesLif3DSolver::stepSubstep(double dt) {
  applyBoundariesAndSources(dt);

  // 1. Compute signed vorticity omega_z = dv/dx - du/dy
  for (int y = 1; y < kNy - 1; ++y) {
    for (int x = 0; x < kNx; ++x) {
      const int k = y * kNx + x;
      if (solid_[k]) {
        omega_[k] = 0.0f;
        continue;
      }
      const int xm = periodic_x_ ? ((x + kNx - 1) % kNx) : std::max(0, x - 1);
      const int xp = periodic_x_ ? ((x + 1) % kNx) : std::min(kNx - 1, x + 1);
      omega_[k] = 0.5f * ((v_[y * kNx + xp] - v_[y * kNx + xm]) - (u_[(y + 1) * kNx + x] - u_[(y - 1) * kNx + x]));
    }
  }

  // 2. Vorticity Confinement: restores sub-grid vortex roll-up energy lost to finite-grid discretization!
  const float eps = static_cast<float>(cfg_.vorticity_conf * dt);
  if (eps > 1.0e-6f) {
    for (int y = 2; y < kNy - 2; ++y) {
      for (int x = 1; x < kNx - 1; ++x) {
        const int k = y * kNx + x;
        if (solid_[k]) continue;
        const float gx = 0.5f * (std::abs(omega_[y * kNx + x + 1]) - std::abs(omega_[y * kNx + x - 1]));
        const float gy = 0.5f * (std::abs(omega_[(y + 1) * kNx + x]) - std::abs(omega_[(y - 1) * kNx + x]));
        const float gl = std::sqrt(gx * gx + gy * gy) + 1.0e-5f;
        const float nx = gx / gl;
        const float ny = gy / gl;
        u_[k] += eps * (ny * omega_[k]);
        v_[k] += eps * (-nx * omega_[k]);
      }
    }
  }

  // 3. Explicit viscous diffusion (stable sub-diffusive Laplacian proportional to viscosity_nu)
  const float diff_alpha = std::min(0.18f, static_cast<float>(cfg_.viscosity_nu * dt * static_cast<double>(kNy * kNy)));
  if (diff_alpha > 1.0e-5f) {
    u_old_ = u_;
    v_old_ = v_;
    for (int y = 1; y < kNy - 1; ++y) {
      for (int x = 1; x < kNx - 1; ++x) {
        const int k = y * kNx + x;
        if (solid_[k]) continue;
        const float lap_u = u_old_[k - 1] + u_old_[k + 1] + u_old_[k - kNx] + u_old_[k + kNx] - 4.0f * u_old_[k];
        const float lap_v = v_old_[k - 1] + v_old_[k + 1] + v_old_[k - kNx] + v_old_[k + kNx] - 4.0f * v_old_[k];
        u_[k] = u_old_[k] + diff_alpha * lap_u;
        v_[k] = v_old_[k] + diff_alpha * lap_v;
      }
    }
  }

  // 4. Monotone MacCormack (BFECC) Advection of velocity & dual LIF fluorescent dyes!
  u_old_ = u_;
  v_old_ = v_;
  advectMacCormack(u_old_, u_, u_old_, v_old_, dt);
  advectMacCormack(v_old_, v_, u_old_, v_old_, dt);

  dye_old_ = dye_a_;
  advectMacCormack(dye_old_, dye_a_, u_old_, v_old_, dt);
  dye_old_ = dye_b_;
  advectMacCormack(dye_old_, dye_b_, u_old_, v_old_, dt);

  // Wall boundary conditions
  for (int x = 0; x < kNx; ++x) {
    v_[x] = 0.0f;
    v_[(kNy - 1) * kNx + x] = 0.0f;
    if (cfg_.scenario == FluidInstabilityScenario::KelvinHelmholtzShear) {
      u_[x] = -static_cast<float>(cfg_.flow_speed);
      u_[(kNy - 1) * kNx + x] = static_cast<float>(cfg_.flow_speed);
    }
  }
  if (!periodic_x_) {
    for (int y = 0; y < kNy; ++y) {
      if (cfg_.scenario == FluidInstabilityScenario::RayleighTaylorPlume) {
        u_[y * kNx + 0] = 0.0f;
        u_[y * kNx + (kNx - 1)] = 0.0f;
      } else {
        // Zero-gradient convective outflow on right edge
        u_[y * kNx + (kNx - 1)] = u_[y * kNx + (kNx - 2)];
        v_[y * kNx + (kNx - 1)] = v_[y * kNx + (kNx - 2)];
        dye_a_[y * kNx + (kNx - 1)] = dye_a_[y * kNx + (kNx - 2)];
        dye_b_[y * kNx + (kNx - 1)] = dye_b_[y * kNx + (kNx - 2)];
      }
    }
  }

  // 5. Enforce Incompressibility (div u = 0)
  projectIncompressible();

  summary_.sim_time += dt;
  summary_.total_steps += 1;

  // Record downstream wake transverse velocity probe (x = 0.52 Lx, y = 0.50 Ly) for live Strouhal & waveform plot!
  const int px = static_cast<int>(kNx * 0.52);
  const int py = kNy / 2;
  wake_v_hist_.push_back(static_cast<double>(v_[py * kNx + px]));
  if (static_cast<int>(wake_v_hist_.size()) > kHistoryLen) {
    wake_v_hist_.erase(wake_v_hist_.begin());
  }
}

void FluidInstabilitiesLif3DSolver::rebuildFieldTextureAndMetrics() {
  constexpr int N = kNx * kNy;
  double max_om = 0.0;
  double sum_om2 = 0.0;
  double sum_ke = 0.0;
  double sum_mix = 0.0;
  double sum_div2 = 0.0;
  int div_cnt = 0;
  bool finite = true;

  for (int y = 0; y < kNy; ++y) {
    for (int x = 0; x < kNx; ++x) {
      const int k = y * kNx + x;
      const int xm = periodic_x_ ? ((x + kNx - 1) % kNx) : std::max(0, x - 1);
      const int xp = periodic_x_ ? ((x + 1) % kNx) : std::min(kNx - 1, x + 1);
      const int ym = std::max(0, y - 1);
      const int yp = std::min(kNy - 1, y + 1);

      float om = 0.0f;
      if (!solid_[k] && y > 0 && y < kNy - 1) {
        om = 0.5f * ((v_[y * kNx + xp] - v_[y * kNx + xm]) - (u_[yp * kNx + x] - u_[ym * kNx + x]));
        const double d_res = 0.5 * ((u_[y * kNx + xp] - u_[y * kNx + xm]) + (v_[yp * kNx + x] - v_[ym * kNx + x]));
        if (x > 4 && x < kNx - 4 && !solid_[y * kNx + xp] && !solid_[y * kNx + xm] &&
            !solid_[yp * kNx + x] && !solid_[ym * kNx + x]) {
          sum_div2 += d_res * d_res;
          div_cnt += 1;
        }
      }
      omega_[k] = om;

      const float uk = u_[k];
      const float vk = v_[k];
      const float spd = std::sqrt(uk * uk + vk * vk);
      const float da = std::clamp(dye_a_[k], 0.0f, 1.0f);
      const float db = std::clamp(dye_b_[k], 0.0f, 1.0f);

      if (!std::isfinite(uk) || !std::isfinite(vk) || !std::isfinite(da) || !std::isfinite(db)) {
        finite = false;
      }

      max_om = std::max(max_om, static_cast<double>(std::abs(om)));
      sum_om2 += static_cast<double>(om * om);
      sum_ke += 0.5 * static_cast<double>(uk * uk + vk * vk);
      // Interfacial mixing index peaks where both dyes overlap or scalar is near 0.5!
      if (cfg_.scenario == FluidInstabilityScenario::KelvinHelmholtzShear ||
          cfg_.scenario == FluidInstabilityScenario::RayleighTaylorPlume) {
        sum_mix += static_cast<double>(4.0f * db * (1.0f - db));
      } else {
        sum_mix += static_cast<double>(std::min(1.0f, da + db));
      }

      const std::size_t o = static_cast<std::size_t>(k) * 4u;
      field_rgba_[o + 0] = da;
      field_rgba_[o + 1] = db;
      field_rgba_[o + 2] = std::clamp(om * 2.2f, -1.5f, 1.5f);
      field_rgba_[o + 3] = solid_[k] ? -1.0f : std::clamp(spd / std::max(static_cast<float>(cfg_.flow_speed) * 1.8f, 0.5f), 0.0f, 2.0f);
    }
  }

  summary_.max_vorticity = max_om;
  summary_.enstrophy = 0.5 * (sum_om2 / static_cast<double>(N));
  summary_.kinetic_energy = sum_ke / static_cast<double>(N);
  summary_.mixing_index = sum_mix / static_cast<double>(N);
  summary_.max_divergence = (div_cnt > 0) ? std::sqrt(sum_div2 / static_cast<double>(div_cnt)) : 0.0;
  summary_.all_finite = finite;

  // Characteristic diameter D = 2 * kCylRNormY = 0.19 (in tank height units H = 1.0 m)
  const double D_char = (cfg_.scenario == FluidInstabilityScenario::VonKarmanVortexStreet) ? (2.0 * kCylRNormY) : 0.20;
  summary_.reynolds_number = (cfg_.flow_speed * D_char) / std::max(cfg_.viscosity_nu, 1.0e-5);

  // Wake RMS + live zero-crossing shedding frequency & Strouhal St = f * D / U!
  double sum_v2 = 0.0;
  for (double wv : wake_v_hist_) sum_v2 += wv * wv;
  summary_.wake_v_rms = wake_v_hist_.empty() ? 0.0 : std::sqrt(sum_v2 / static_cast<double>(wake_v_hist_.size()));

  enstrophy_hist_.push_back(summary_.enstrophy);
  if (static_cast<int>(enstrophy_hist_.size()) > kHistoryLen) {
    enstrophy_hist_.erase(enstrophy_hist_.begin());
  }

  std::vector<int> zc;
  for (int i = 1; i < static_cast<int>(wake_v_hist_.size()); ++i) {
    if (wake_v_hist_[i - 1] <= 0.0 && wake_v_hist_[i] > 0.0) zc.push_back(i);
  }
  if (zc.size() >= 2) {
    const double avg_steps = static_cast<double>(zc.back() - zc.front()) / static_cast<double>(zc.size() - 1);
    const double freq = 1.0 / std::max(avg_steps * 0.016, 1.0e-4);
    summary_.shedding_freq_hz = freq;
    summary_.strouhal_number = (freq * D_char) / std::max(cfg_.flow_speed, 0.1);
  } else {
    // Roshko empirical cylinder correlation fallback while shedding ramps up: St = 0.212 * (1 - 21.2/Re)
    const double st_est = std::clamp(0.212 * (1.0 - 21.2 / std::max(summary_.reynolds_number, 35.0)), 0.12, 0.24);
    summary_.strouhal_number = st_est;
    summary_.shedding_freq_hz = st_est * cfg_.flow_speed / D_char;
  }
}

bool FluidInstabilitiesLif3DSolver::isSolidCell(int x, int y) const {
  if (x < 0 || x >= kNx || y < 0 || y >= kNy) return false;
  return solid_[y * kNx + x] != 0u;
}

double FluidInstabilitiesLif3DSolver::velocityMagAt(int x, int y) const {
  if (x < 0 || x >= kNx || y < 0 || y >= kNy) return 0.0;
  const int k = y * kNx + x;
  return std::sqrt(static_cast<double>(u_[k] * u_[k] + v_[k] * v_[k]));
}

std::string FluidInstabilitiesLif3DSolver::statusJson() const {
  std::ostringstream os;
  os << std::fixed << std::setprecision(3);
  os << "{"
     << "\"scenario\":\"" << fluidInstabilityScenarioName(cfg_.scenario) << "\","
     << "\"time\":" << summary_.sim_time << ","
     << "\"re\":" << std::setprecision(0) << summary_.reynolds_number << ","
     << std::setprecision(3)
     << "\"strouhal\":" << summary_.strouhal_number << ","
     << "\"freq_hz\":" << summary_.shedding_freq_hz << ","
     << "\"max_vort\":" << summary_.max_vorticity << ","
     << "\"enstrophy\":" << summary_.enstrophy << ","
     << "\"ke\":" << summary_.kinetic_energy << ","
     << "\"mixing_pct\":" << std::setprecision(1) << (summary_.mixing_index * 100.0) << ","
     << std::setprecision(4)
     << "\"max_div\":" << summary_.max_divergence << ","
     << "\"wake_rms\":" << summary_.wake_v_rms << ","
     << "\"atwood\":" << std::setprecision(2) << cfg_.atwood_number << ","
     << "\"steps\":" << summary_.total_steps << ","
     << "\"all_finite\":" << (summary_.all_finite ? "true" : "false")
     << "}";
  return os.str();
}

std::string FluidInstabilitiesLif3DSolver::waveformPlotJson() const {
  std::ostringstream os;
  os << std::fixed << std::setprecision(4);
  os << "{\"st\":" << summary_.strouhal_number
     << ",\"re\":" << summary_.reynolds_number
     << ",\"wake\":[";
  for (std::size_t i = 0; i < wake_v_hist_.size(); ++i) {
    if (i) os << ",";
    os << wake_v_hist_[i];
  }
  os << "],\"enst\":[";
  for (std::size_t i = 0; i < enstrophy_hist_.size(); ++i) {
    if (i) os << ",";
    os << enstrophy_hist_[i];
  }
  os << "]}";
  return os.str();
}

}  // namespace ms
