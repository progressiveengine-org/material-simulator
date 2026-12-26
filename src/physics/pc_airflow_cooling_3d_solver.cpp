// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/pc_airflow_cooling_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace ms {

namespace {

constexpr double kPi = 3.14159265358979323846;

inline double clampD(double v, double lo, double hi) noexcept {
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}
inline float clampF(float v, float lo, float hi) noexcept {
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}
inline double nextRand01(std::uint32_t& s) noexcept {
  s = s * 1664525u + 1013904223u;
  return static_cast<double>((s >> 8u) & 0xFFFFu) / 65536.0;
}

// Smooth thermal colormap: 22 C crisp ice-cyan -> 34 C emerald -> 48 C golden amber -> 66 C+ crimson!
inline void thermalColorRgb(float temp_c, float amb_c, float& r, float& g, float& b) noexcept {
  const float t = clampF((temp_c - amb_c) / 42.0f, 0.0f, 1.0f);
  if (t < 0.30f) {
    const float u = t / 0.30f;
    r = 0.08f + 0.08f * u;
    g = 0.72f + 0.24f * u;
    b = 1.00f - 0.14f * u;
  } else if (t < 0.62f) {
    const float u = (t - 0.30f) / 0.32f;
    r = 0.16f + 0.82f * u;
    g = 0.96f - 0.16f * u;
    b = 0.86f - 0.76f * u;
  } else {
    const float u = (t - 0.62f) / 0.38f;
    r = 0.98f + 0.02f * u;
    g = 0.80f - 0.62f * u;
    b = 0.10f + 0.06f * u;
  }
}

}  // namespace

PcCoolingPreset parsePcCoolingPreset(std::string_view name) noexcept {
  if (name == "choked_glass" || name == "glass") return PcCoolingPreset::ChokedGlassFront;
  if (name == "negative_pressure" || name == "negative") return PcCoolingPreset::NegativeAllExhaust;
  if (name == "top_front_conflict" || name == "noctua_conflict") return PcCoolingPreset::TopFrontConflict;
  if (name == "clogged_dust" || name == "dust") return PcCoolingPreset::CloggedDustFilter;
  return PcCoolingPreset::BalancedPositiveMesh;
}

double estimateFanNoiseDba(double intake_rpm, double exhaust_rpm, int active_fans) noexcept {
  const double r_in = std::max(300.0, intake_rpm);
  const double r_ex = std::max(300.0, exhaust_rpm);
  const double base = 17.5 + 24.0 * std::log10(0.5 * (r_in + r_ex) / 550.0);
  const double fan_add = 3.0 * std::log2(static_cast<double>(std::max(1, active_fans)));
  return clampD(base + fan_add, 18.0, 58.0);
}

PcAirflowCooling3DSolver::PcAirflowCooling3DSolver(const PcAirflowConfig& cfg) {
  reset(cfg);
}

void PcAirflowCooling3DSolver::reset(const PcAirflowConfig& cfg) {
  cfg_ = cfg;
  cfg_.intake_rpm = clampD(cfg_.intake_rpm, 400.0, 2600.0);
  cfg_.exhaust_rpm = clampD(cfg_.exhaust_rpm, 400.0, 2600.0);
  cfg_.cpu_tdp_w = clampD(cfg_.cpu_tdp_w, 65.0, 320.0);
  cfg_.gpu_tdp_w = clampD(cfg_.gpu_tdp_w, 120.0, 550.0);
  cfg_.dust_clog_pct = clampD(cfg_.dust_clog_pct, 0.0, 95.0);
  cfg_.ambient_c = clampD(cfg_.ambient_c, 15.0, 38.0);

  constexpr std::size_t N3 = static_cast<std::size_t>(kNx * kNy * kNz);
  u_.assign(N3, 0.0f); v_.assign(N3, 0.0f); w_.assign(N3, 0.0f);
  u_tmp_.assign(N3, 0.0f); v_tmp_.assign(N3, 0.0f); w_tmp_.assign(N3, 0.0f);
  p_.assign(N3, 0.0f); div_.assign(N3, 0.0f);
  temp_.assign(N3, static_cast<float>(cfg_.ambient_c));
  temp_tmp_.assign(N3, static_cast<float>(cfg_.ambient_c));
  solid_.assign(N3, 0u);
  porous_drag_.assign(N3, 0.0f);

  time_s_ = 0.0;
  cpu_c_ = cfg_.ambient_c + 12.0;
  gpu_c_ = cfg_.ambient_c + 14.0;
  vrm_c_ = cfg_.ambient_c + 8.0;
  nvme_c_ = cfg_.ambient_c + 8.0;
  history_.clear();
  rng_ = 0xA1F03D9Bu;

  configureFansAndObstacles();

  tracers_.resize(static_cast<std::size_t>(kTracerCount));
  for (auto& tr : tracers_) {
    respawnTracer(tr);
    tr.age_s = static_cast<float>(nextRand01(rng_) * tr.max_age_s);
  }

  // Warm up 12 quick CFD steps so velocity streamlines are immediately vivid on frame 1!
  for (int k = 0; k < 12; ++k) {
    stepCfdFluid(0.016);
    stepTracers(0.016);
  }
  updateSummary();
}

void PcAirflowCooling3DSolver::updateLiveControls(const PcAirflowConfig& cfg) {
  cfg_ = cfg;
  cfg_.intake_rpm = clampD(cfg_.intake_rpm, 400.0, 2600.0);
  cfg_.exhaust_rpm = clampD(cfg_.exhaust_rpm, 400.0, 2600.0);
  cfg_.cpu_tdp_w = clampD(cfg_.cpu_tdp_w, 65.0, 320.0);
  cfg_.gpu_tdp_w = clampD(cfg_.gpu_tdp_w, 120.0, 550.0);
  cfg_.dust_clog_pct = clampD(cfg_.dust_clog_pct, 0.0, 95.0);
  cfg_.ambient_c = clampD(cfg_.ambient_c, 15.0, 38.0);
  configureFansAndObstacles();
}

void PcAirflowCooling3DSolver::configureFansAndObstacles() {
  // 1. Setup 6 Case Fans + 1 CPU Tower Fan + 3 GPU Fans in real ATX Mid-Tower geometry!
  //    Front intake wall is at +X (+0.58), Rear exhaust IO wall is at -X (-0.58), Top is +Y (+1.18), PSU shroud at bottom (+0.06..0.30)
  fans_.clear();
  const bool front_choked = (cfg_.preset == PcCoolingPreset::ChokedGlassFront);
  const bool neg_press = (cfg_.preset == PcCoolingPreset::NegativeAllExhaust);
  const bool top_front_exh = (cfg_.preset == PcCoolingPreset::TopFrontConflict && !cfg_.top_front_intake);
  const bool top_front_in = cfg_.top_front_intake;

  const double dust_factor = 1.0 - 0.72 * std::pow(cfg_.dust_clog_pct * 0.01, 1.35);
  const double glass_factor = front_choked ? 0.24 : 1.0;
  const double eff_in_rpm = cfg_.intake_rpm * dust_factor * glass_factor;

  // 3x 120 mm Front Intake Fans (blowing -X into the case)
  fans_.push_back({"Front Top Intake",    +0.57f, 0.96f, 0.0f, -1.0f, 0.0f, 0.0f, 0.135f, eff_in_rpm, 0.0, true, !neg_press});
  fans_.push_back({"Front Mid Intake",    +0.57f, 0.65f, 0.0f, -1.0f, 0.0f, 0.0f, 0.135f, eff_in_rpm, 0.0, true, true});
  fans_.push_back({"Front Low Intake",    +0.57f, 0.34f, 0.0f, -1.0f, 0.0f, 0.0f, 0.135f, eff_in_rpm, 0.0, true, !neg_press});

  // 1x 120 mm Rear Exhaust Fan (blowing -X out the back IO)
  fans_.push_back({"Rear Exhaust",        -0.57f, 0.88f, 0.0f, -1.0f, 0.0f, 0.0f, 0.135f, cfg_.exhaust_rpm, 0.0, false, true});

  // 2x 120 mm Top Fans (Rear-Top always exhaust; Front-Top toggles Exhaust vs Noctua Intake!)
  fans_.push_back({"Top Rear Exhaust",    -0.22f, 1.18f, 0.0f,  0.0f, 1.0f, 0.0f, 0.135f, cfg_.exhaust_rpm, 0.0, false, true});
  const bool tf_active = neg_press || top_front_exh || top_front_in;
  fans_.push_back({top_front_in ? "Top Front Intake (Noctua)" : "Top Front Exhaust",
                   +0.18f, 1.18f, 0.0f, 0.0f, top_front_in ? -1.0f : 1.0f, 0.0f, 0.135f,
                   top_front_in ? eff_in_rpm : cfg_.exhaust_rpm, 0.0, top_front_in, tf_active});

  // Internal CPU Dual-Tower Fan (blowing -X through fin stack toward Rear Exhaust!)
  fans_.push_back({"CPU Tower Fan",       -0.06f, 0.86f, -0.04f, -1.0f, 0.0f, 0.0f, 0.125f,
                   std::max(1100.0, 0.5 * (cfg_.intake_rpm + cfg_.exhaust_rpm) * 1.15), 0.0, true, true});

  // 2. Rasterize solid obstacles & Darcy-Forchheimer porous fin zones into 28x24x14 CFD grid!
  std::fill(solid_.begin(), solid_.end(), 0u);
  std::fill(porous_drag_.begin(), porous_drag_.end(), 0.0f);

  const double dust_drag = 0.4 + 14.0 * std::pow(cfg_.dust_clog_pct * 0.01, 1.8) + (front_choked ? 22.0 : 0.0);

  for (int k = 0; k < kNz; ++k) {
    const double wz = kCaseZMin + (static_cast<double>(k) + 0.5) / static_cast<double>(kNz) * (kCaseZMax - kCaseZMin);
    for (int j = 0; j < kNy; ++j) {
      const double wy = kCaseYMin + (static_cast<double>(j) + 0.5) / static_cast<double>(kNy) * (kCaseYMax - kCaseYMin);
      for (int i = 0; i < kNx; ++i) {
        const double wx = kCaseXMin + (static_cast<double>(i) + 0.5) / static_cast<double>(kNx) * (kCaseXMax - kCaseXMin);
        const std::size_t id = idx3(i, j, k);

        // PSU Shroud Solid Chamber (bottom rear-to-mid bay)
        if (wy < 0.27 && wx < 0.28) {
          solid_[id] = 1u;
          continue;
        }
        // Motherboard rear PCB tray along -Z back wall
        if (wz < -0.23 && wx > -0.54 && wx < 0.24 && wy > 0.28 && wy < 1.12) {
          solid_[id] = 1u;
          continue;
        }
        // Triple-Slot Flagship GPU Core PCB Block (x in [-0.52, +0.26], y in [0.46, 0.56], z in [-0.20, +0.16])
        // Notice: x in [+0.10, +0.28] is the modern RTX Flow-Through fin cutout (porous instead of solid!)
        if (wy > 0.46 && wy < 0.56 && wz > -0.20 && wz < 0.16) {
          if (wx > -0.52 && wx <= 0.10) {
            solid_[id] = 1u;
            continue;
          } else if (wx > 0.10 && wx < 0.30) {
            porous_drag_[id] = 2.6f;  // RTX flow-through fin stack lets air blow upward!
          }
        }
        // Dual-Tower CPU Fin Stack (porous aluminum fins with moderate channel drag)
        if (wx > -0.30 && wx < -0.04 && wy > 0.72 && wy < 1.00 && wz > -0.18 && wz < 0.12) {
          porous_drag_[id] = 2.2f;
        }
        // Front Dust Filter / Glass Faceplate Porous Barrier (rightmost voxel layer)
        if (i >= kNx - 2) {
          porous_drag_[id] = static_cast<float>(dust_drag);
        }
      }
    }
  }
}

void PcAirflowCooling3DSolver::sampleFieldTrilinear(
    double wx, double wy, double wz,
    double& out_u, double& out_v, double& out_w, double& out_temp) const noexcept {
  const double gx = clampD(((wx - kCaseXMin) / (kCaseXMax - kCaseXMin)) * (kNx - 1), 0.0, kNx - 1.001);
  const double gy = clampD(((wy - kCaseYMin) / (kCaseYMax - kCaseYMin)) * (kNy - 1), 0.0, kNy - 1.001);
  const double gz = clampD(((wz - kCaseZMin) / (kCaseZMax - kCaseZMin)) * (kNz - 1), 0.0, kNz - 1.001);
  const int i0 = static_cast<int>(gx), j0 = static_cast<int>(gy), k0 = static_cast<int>(gz);
  const int i1 = std::min(kNx - 1, i0 + 1), j1 = std::min(kNy - 1, j0 + 1), k1 = std::min(kNz - 1, k0 + 1);
  const double fx = gx - i0, fy = gy - j0, fz = gz - k0;

  auto lerpField = [&](const std::vector<float>& f) noexcept -> double {
    const double c000 = f[idx3(i0, j0, k0)], c100 = f[idx3(i1, j0, k0)];
    const double c010 = f[idx3(i0, j1, k0)], c110 = f[idx3(i1, j1, k0)];
    const double c001 = f[idx3(i0, j0, k1)], c101 = f[idx3(i1, j0, k1)];
    const double c011 = f[idx3(i0, j1, k1)], c111 = f[idx3(i1, j1, k1)];
    const double c00 = c000 + (c100 - c000) * fx;
    const double c10 = c010 + (c110 - c010) * fx;
    const double c01 = c001 + (c101 - c001) * fx;
    const double c11 = c011 + (c111 - c011) * fx;
    const double c0 = c00 + (c10 - c00) * fy;
    const double c1 = c01 + (c11 - c01) * fy;
    return c0 + (c1 - c0) * fz;
  };
  out_u = lerpField(u_);
  out_v = lerpField(v_);
  out_w = lerpField(w_);
  out_temp = lerpField(temp_);
}

void PcAirflowCooling3DSolver::stepCfdFluid(double dt) {
  const float dx = static_cast<float>((kCaseXMax - kCaseXMin) / static_cast<double>(kNx));
  const float dy = static_cast<float>((kCaseYMax - kCaseYMin) / static_cast<double>(kNy));
  const float dz = static_cast<float>((kCaseZMax - kCaseZMin) / static_cast<double>(kNz));
  const float amb = static_cast<float>(cfg_.ambient_c);
  const float fdt = static_cast<float>(dt);

  // 1. Apply Fan Actuator Disk Momentum + Boussinesq Thermal Buoyancy + Darcy Porous Drag!
  double in_cfm_sum = 0.0, ex_cfm_sum = 0.0;
  for (auto& fan : fans_) {
    if (!fan.active) continue;
    fan.angle_rad += (fan.rpm * (2.0 * kPi / 60.0)) * dt;
    // Standard 120 mm fan delivers ~42 CFM @ 1200 RPM (~2.8 m/s face velocity)
    const float jet_spd = static_cast<float>(clampD(fan.rpm / 430.0, 0.35, 6.2));
    if (fan.name.find("Front") == 0 || fan.name.find("Top Front Intake") == 0) {
      in_cfm_sum += fan.rpm * 0.036;
    } else if (fan.name.find("Rear") == 0 || fan.name.find("Top Rear") == 0 || fan.name.find("Top Front Exhaust") == 0) {
      ex_cfm_sum += fan.rpm * 0.036;
    }

    for (int k = 1; k < kNz - 1; ++k) {
      const float wz = static_cast<float>(kCaseZMin) + (static_cast<float>(k) + 0.5f) * dz;
      for (int j = 1; j < kNy - 1; ++j) {
        const float wy = static_cast<float>(kCaseYMin) + (static_cast<float>(j) + 0.5f) * dy;
        for (int i = 1; i < kNx - 1; ++i) {
          const std::size_t id = idx3(i, j, k);
          if (solid_[id]) continue;
          const float wx = static_cast<float>(kCaseXMin) + (static_cast<float>(i) + 0.5f) * dx;
          const float rx = wx - fan.x, ry = wy - fan.y, rz = wz - fan.z;
          const float axial = rx * fan.nx + ry * fan.ny + rz * fan.nz;
          if (std::abs(axial) > 0.11f) continue;
          const float rad2 = (rx * rx + ry * ry + rz * rz) - axial * axial;
          if (rad2 < fan.radius_m * fan.radius_m) {
            const float w_prof = 1.0f - 0.35f * (rad2 / (fan.radius_m * fan.radius_m));
            const float target_u = fan.nx * jet_spd * w_prof;
            const float target_v = fan.ny * jet_spd * w_prof;
            const float target_w = fan.nz * jet_spd * w_prof;
            const float gain = std::min(1.0f, 14.0f * fdt);
            u_[id] += (target_u - u_[id]) * gain;
            v_[id] += (target_v - v_[id]) * gain;
            w_[id] += (target_w - w_[id]) * gain;
            // Intake fans continuously inject crisp ambient room air!
            if (fan.is_intake && fan.name.find("CPU") != 0) {
              temp_[id] += (amb - temp_[id]) * std::min(1.0f, 18.0f * fdt);
            }
          }
        }
      }
    }
  }
  // GPU 3-Fan Shroud upward flow-through boost (draws cool air from under GPU and pushes up through right cutout!)
  {
    const float gpu_jet = static_cast<float>(clampD(0.9 + cfg_.gpu_tdp_w / 240.0, 1.0, 3.2));
    for (int k = 2; k < kNz - 2; ++k) {
      const float wz = static_cast<float>(kCaseZMin) + (static_cast<float>(k) + 0.5f) * dz;
      if (wz < -0.18f || wz > 0.14f) continue;
      for (int j = 7; j < 13; ++j) {
        for (int i = 15; i < 22; ++i) {
          const std::size_t id = idx3(i, j, k);
          if (!solid_[id]) {
            v_[id] += (gpu_jet - v_[id]) * std::min(1.0f, 9.0f * fdt);
          }
        }
      }
    }
  }

  // Case Static Pressure Delta_P (Pa): positive when intake CFM > exhaust CFM and side glass is closed!
  intake_cfm_ = in_cfm_sum;
  exhaust_cfm_ = ex_cfm_sum;
  const double net_cfm = intake_cfm_ - exhaust_cfm_;
  case_dp_pa_ = cfg_.side_glass_closed ? clampD(net_cfm * 0.085, -14.0, +14.0) : 0.0;

  // Boussinesq Buoyancy (+Y lift for hot air) + Darcy Porous Drag + Hardware Heat Injection
  const float buoy_beta = 0.052f;  // Boussinesq thermal expansion acceleration (m/(s^2*K))
  for (int k = 1; k < kNz - 1; ++k) {
    const float wz = static_cast<float>(kCaseZMin) + (static_cast<float>(k) + 0.5f) * dz;
    for (int j = 1; j < kNy - 1; ++j) {
      const float wy = static_cast<float>(kCaseYMin) + (static_cast<float>(j) + 0.5f) * dy;
      for (int i = 1; i < kNx - 1; ++i) {
        const std::size_t id = idx3(i, j, k);
        if (solid_[id]) {
          u_[id] = v_[id] = w_[id] = 0.0f;
          continue;
        }
        const float wx = static_cast<float>(kCaseXMin) + (static_cast<float>(i) + 0.5f) * dx;
        // Hot air rises by buoyancy!
        v_[id] += buoy_beta * std::max(0.0f, temp_[id] - amb) * fdt;

        // Darcy porous drag (dust filter + fin stacks)
        if (porous_drag_[id] > 0.01f) {
          const float damp = std::exp(-porous_drag_[id] * fdt);
          u_[id] *= damp; v_[id] *= damp; w_[id] *= damp;
        }

        // Inject real conjugate heat from CPU Tower, GPU Backplate/Fins, VRM, and NVMe SSD into surrounding air!
        if (wx > -0.32f && wx < -0.02f && wy > 0.72f && wy < 1.00f && wz > -0.18f && wz < 0.12f) {
          const float heat_c = static_cast<float>((cpu_c_ - temp_[id]) * 2.8 * dt);
          temp_[id] = clampF(temp_[id] + heat_c, amb, 105.0f);
        }
        if (wx > -0.52f && wx < 0.30f && wy > 0.42f && wy < 0.64f && wz > -0.20f && wz < 0.16f) {
          const float heat_g = static_cast<float>((gpu_c_ - temp_[id]) * 3.1 * dt);
          temp_[id] = clampF(temp_[id] + heat_g, amb, 100.0f);
        }
        if (wx > -0.36f && wx < -0.04f && wy > 0.96f && wy < 1.12f && wz < -0.12f) {
          temp_[id] = clampF(temp_[id] + static_cast<float>((vrm_c_ - temp_[id]) * 1.8 * dt), amb, 110.0f);
        }
        if (wx > -0.32f && wx < 0.04f && wy > 0.58f && wy < 0.70f && wz < -0.10f) {
          temp_[id] = clampF(temp_[id] + static_cast<float>((nvme_c_ - temp_[id]) * 1.6 * dt), amb, 95.0f);
        }
      }
    }
  }

  // 2. Semi-Lagrangian 3D Advection of (u, v, w, T)
  for (int k = 1; k < kNz - 1; ++k) {
    for (int j = 1; j < kNy - 1; ++j) {
      for (int i = 1; i < kNx - 1; ++i) {
        const std::size_t id = idx3(i, j, k);
        if (solid_[id]) {
          u_tmp_[id] = v_tmp_[id] = w_tmp_[id] = 0.0f;
          temp_tmp_[id] = temp_[id];
          continue;
        }
        const double wx = kCaseXMin + (static_cast<double>(i) + 0.5) * dx - static_cast<double>(u_[id]) * dt;
        const double wy = kCaseYMin + (static_cast<double>(j) + 0.5) * dy - static_cast<double>(v_[id]) * dt;
        const double wz = kCaseZMin + (static_cast<double>(k) + 0.5) * dz - static_cast<double>(w_[id]) * dt;
        double su = 0, sv = 0, sw = 0, st = amb;
        sampleFieldTrilinear(wx, wy, wz, su, sv, sw, st);
        // Subtle viscous & thermal diffusion with 6-neighbor average
        const float lap_t = (temp_[idx3(i - 1, j, k)] + temp_[idx3(i + 1, j, k)] +
                             temp_[idx3(i, j - 1, k)] + temp_[idx3(i, j + 1, k)] +
                             temp_[idx3(i, j, k - 1)] + temp_[idx3(i, j, k + 1)] - 6.0f * temp_[id]);
        u_tmp_[id] = static_cast<float>(su * 0.992);
        v_tmp_[id] = static_cast<float>(sv * 0.992);
        w_tmp_[id] = static_cast<float>(sw * 0.992);
        temp_tmp_[id] = clampF(static_cast<float>(st) + 0.045f * lap_t, amb, 110.0f);
      }
    }
  }
  u_.swap(u_tmp_); v_.swap(v_tmp_); w_.swap(w_tmp_); temp_.swap(temp_tmp_);

  // 3. Enforce Boundary Conditions (Solid Glass / Open Side Panel / Exhaust Outflow)
  for (int k = 0; k < kNz; ++k) {
    for (int j = 0; j < kNy; ++j) {
      // Rear exhaust opening (-X) & Front intake mesh (+X)
      const std::size_t il = idx3(0, j, k), il1 = idx3(1, j, k);
      const std::size_t ir = idx3(kNx - 1, j, k), ir1 = idx3(kNx - 2, j, k);
      u_[il] = std::min(0.0f, u_[il1]); v_[il] = v_[il1]; w_[il] = w_[il1]; temp_[il] = temp_[il1];
      u_[ir] = u_[ir1]; v_[ir] = 0.0f; w_[ir] = 0.0f; temp_[ir] = amb;
    }
  }
  for (int k = 0; k < kNz; ++k) {
    for (int i = 0; i < kNx; ++i) {
      const std::size_t ib = idx3(i, 0, k), it = idx3(i, kNy - 1, k), it1 = idx3(i, kNy - 2, k);
      v_[ib] = 0.0f; u_[ib] *= 0.8f; w_[ib] *= 0.8f;
      // Top mesh allows exhaust out (+Y) or Noctua intake in (-Y)
      u_[it] = u_[it1]; v_[it] = v_[it1]; w_[it] = w_[it1]; temp_[it] = temp_[it1];
    }
  }
  for (int j = 0; j < kNy; ++j) {
    for (int i = 0; i < kNx; ++i) {
      // Rear motherboard side wall (-Z) is always solid; Front glass side (+Z) seals if closed, bleeds if open!
      w_[idx3(i, j, 0)] = 0.0f;
      const std::size_t iz = idx3(i, j, kNz - 1);
      if (cfg_.side_glass_closed) {
        w_[iz] = 0.0f;
      } else {
        // Open side panel bleeds heat directly to room ambient!
        temp_[iz] += (amb - temp_[iz]) * 0.25f;
      }
    }
  }

  // 4. Incompressible Poisson Pressure Projection (10 SOR iterations -> div(u) = 0 around GPU & CPU!)
  const float inv_2dx = 0.5f / dx, inv_2dy = 0.5f / dy, inv_2dz = 0.5f / dz;
  for (int k = 1; k < kNz - 1; ++k) {
    for (int j = 1; j < kNy - 1; ++j) {
      for (int i = 1; i < kNx - 1; ++i) {
        const std::size_t id = idx3(i, j, k);
        if (solid_[id]) { div_[id] = 0.0f; p_[id] = 0.0f; continue; }
        div_[id] = (u_[idx3(i + 1, j, k)] - u_[idx3(i - 1, j, k)]) * inv_2dx +
                   (v_[idx3(i, j + 1, k)] - v_[idx3(i, j - 1, k)]) * inv_2dy +
                   (w_[idx3(i, j, k + 1)] - w_[idx3(i, j, k - 1)]) * inv_2dz;
      }
    }
  }
  const float h2 = dx * dx;
  for (int iter = 0; iter < 10; ++iter) {
    for (int k = 1; k < kNz - 1; ++k) {
      for (int j = 1; j < kNy - 1; ++j) {
        for (int i = 1; i < kNx - 1; ++i) {
          const std::size_t id = idx3(i, j, k);
          if (solid_[id]) continue;
          const float p_new = (p_[idx3(i - 1, j, k)] + p_[idx3(i + 1, j, k)] +
                               p_[idx3(i, j - 1, k)] + p_[idx3(i, j + 1, k)] +
                               p_[idx3(i, j, k - 1)] + p_[idx3(i, j, k + 1)] - h2 * div_[id]) * (1.0f / 6.0f);
          p_[id] = p_[id] + 1.35f * (p_new - p_[id]);
        }
      }
    }
  }
  double max_spd = 0.0;
  for (int k = 1; k < kNz - 1; ++k) {
    for (int j = 1; j < kNy - 1; ++j) {
      for (int i = 1; i < kNx - 1; ++i) {
        const std::size_t id = idx3(i, j, k);
        if (solid_[id]) { u_[id] = v_[id] = w_[id] = 0.0f; continue; }
        u_[id] = clampF(u_[id] - (p_[idx3(i + 1, j, k)] - p_[idx3(i - 1, j, k)]) * inv_2dx * 0.45f, -7.5f, 7.5f);
        v_[id] = clampF(v_[id] - (p_[idx3(i, j + 1, k)] - p_[idx3(i, j - 1, k)]) * inv_2dy * 0.45f, -7.5f, 7.5f);
        w_[id] = clampF(w_[id] - (p_[idx3(i, j, k + 1)] - p_[idx3(i, j, k - 1)]) * inv_2dz * 0.45f, -7.5f, 7.5f);
        max_spd = std::max(max_spd, static_cast<double>(std::sqrt(u_[id] * u_[id] + v_[id] * v_[id] + w_[id] * w_[id])));
      }
    }
  }
  peak_spd_ms_ = max_spd;
}

void PcAirflowCooling3DSolver::stepThermalConjugate(double dt) {
  // Sample local air velocity & incoming air temperature right at each PC hardware heatsink!
  auto sampleZone = [&](double wx, double wy, double wz, double& out_spd, double& out_t) {
    double u = 0, v = 0, w = 0, t = cfg_.ambient_c;
    sampleFieldTrilinear(wx, wy, wz, u, v, w, t);
    out_spd = std::sqrt(u * u + v * v + w * w);
    out_t = t;
  };

  double spd_cpu = 0, t_cpu_in = cfg_.ambient_c;
  double spd_gpu = 0, t_gpu_in = cfg_.ambient_c;
  double spd_vrm = 0, t_vrm_in = cfg_.ambient_c;
  double spd_nvme = 0, t_nvme_in = cfg_.ambient_c;

  // CPU cooler intake is right on the front face of the dual-tower (x = +0.02, y = 0.86)
  sampleZone(+0.02, 0.86, 0.0, spd_cpu, t_cpu_in);
  // GPU bottom intake is right underneath the triple-fan shroud (x = -0.08, y = 0.40)
  sampleZone(-0.08, 0.40, 0.0, spd_gpu, t_gpu_in);
  // VRM heatsinks sit above CPU socket near rear wall (x = -0.22, y = 1.04)
  sampleZone(-0.22, 1.04, -0.14, spd_vrm, t_vrm_in);
  // M.2 NVMe sits right in the thermal shadow between GPU backplate & CPU tower (x = -0.14, y = 0.62)
  sampleZone(-0.14, 0.62, -0.14, spd_nvme, t_nvme_in);

  // Forced convection conductance G = G_0 + G_v * spd^0.75 (W/K)
  const double flow_scale = clampD(intake_cfm_ / 120.0, 0.22, 1.85);
  const double open_bonus = cfg_.side_glass_closed ? 1.0 : 1.08;
  // Top-front exhaust conflict penalty: steals cold intake air before it hits the CPU tower!
  const double top_theft = (cfg_.preset == PcCoolingPreset::TopFrontConflict && !cfg_.top_front_intake) ? 0.84 : 1.0;

  const double g_cpu = (1.65 + 3.45 * std::pow(spd_cpu * flow_scale * top_theft + 0.12, 0.72)) * open_bonus;
  const double g_gpu = (2.80 + 6.40 * std::pow(spd_gpu * flow_scale + 0.16, 0.72)) * open_bonus;
  const double g_vrm = (0.55 + 1.35 * std::pow(spd_vrm * flow_scale + 0.10, 0.72)) * open_bonus;
  const double g_nvme = (0.20 + 0.48 * std::pow(spd_nvme * flow_scale + 0.08, 0.72)) * open_bonus;

  // Target steady-state temperatures with accelerated thermal time constants (so user sees clear stabilization in ~6-10s!)
  const double cpu_eq = std::min(104.0, t_cpu_in + cfg_.cpu_tdp_w / g_cpu);
  const double gpu_eq = std::min(96.0,  t_gpu_in + cfg_.gpu_tdp_w / g_gpu);
  const double vrm_eq = std::min(108.0, t_vrm_in + 62.0 / g_vrm);
  const double nvme_eq = std::min(92.0, t_nvme_in + 13.5 / g_nvme);

  cpu_c_ += (cpu_eq - cpu_c_) * std::min(1.0, 0.55 * dt);
  gpu_c_ += (gpu_eq - gpu_c_) * std::min(1.0, 0.48 * dt);
  vrm_c_ += (vrm_eq - vrm_c_) * std::min(1.0, 0.42 * dt);
  nvme_c_ += (nvme_eq - nvme_c_) * std::min(1.0, 0.45 * dt);

  // Compute mean exhaust temperature & stagnant hot recirculation fraction
  double ex_sum = 0.0;
  int ex_cnt = 0;
  int hot_stag = 0, fluid_cells = 0;
  for (int k = 1; k < kNz - 1; ++k) {
    for (int j = 1; j < kNy - 1; ++j) {
      for (int i = 1; i < kNx - 1; ++i) {
        const std::size_t id = idx3(i, j, k);
        if (solid_[id]) continue;
        ++fluid_cells;
        const double spd = std::sqrt(u_[id] * u_[id] + v_[id] * v_[id] + w_[id] * w_[id]);
        if (temp_[id] > static_cast<float>(cfg_.ambient_c + 18.0) && spd < 0.55) ++hot_stag;
        if (i <= 2 || j >= kNy - 3) {
          ex_sum += temp_[id];
          ++ex_cnt;
        }
      }
    }
  }
  exhaust_air_c_ = (ex_cnt > 0) ? (ex_sum / static_cast<double>(ex_cnt)) : cfg_.ambient_c;
  hot_recirc_pct_ = (fluid_cells > 0) ? (100.0 * static_cast<double>(hot_stag) / static_cast<double>(fluid_cells)) : 0.0;
}

void PcAirflowCooling3DSolver::respawnTracer(PcAirTracer3D& tr) {
  // Seed 80% of smoke tracers at active intake fan discs, 20% in GPU flow-through / lower intake
  std::vector<int> intake_idxs;
  for (int i = 0; i < static_cast<int>(fans_.size()); ++i) {
    if (fans_[i].active && fans_[i].is_intake && fans_[i].name.find("CPU") != 0) intake_idxs.push_back(i);
  }
  if (!intake_idxs.empty() && nextRand01(rng_) < 0.82) {
    const auto& f = fans_[intake_idxs[static_cast<std::size_t>(nextRand01(rng_) * intake_idxs.size()) % intake_idxs.size()]];
    const double a = nextRand01(rng_) * 2.0 * kPi;
    const double r = std::sqrt(nextRand01(rng_)) * f.radius_m * 0.92;
    if (std::abs(f.nx) > 0.5f) {
      tr.x = f.x - 0.02f;
      tr.y = f.y + static_cast<float>(std::cos(a) * r);
      tr.z = f.z + static_cast<float>(std::sin(a) * r);
    } else {
      tr.x = f.x + static_cast<float>(std::cos(a) * r);
      tr.y = f.y - 0.02f;
      tr.z = f.z + static_cast<float>(std::sin(a) * r);
    }
  } else {
    // Lower front / PCIe gap seepage tracer (reveals negative pressure dust suction & GPU recirculation!)
    tr.x = static_cast<float>(kCaseXMax - 0.04 - 0.55 * nextRand01(rng_));
    tr.y = static_cast<float>(0.30 + 0.22 * nextRand01(rng_));
    tr.z = static_cast<float>((nextRand01(rng_) - 0.5) * 0.44);
  }
  tr.temp_c = static_cast<float>(cfg_.ambient_c);
  tr.age_s = 0.0f;
  tr.max_age_s = static_cast<float>(1.1 + 1.3 * nextRand01(rng_));
}

void PcAirflowCooling3DSolver::stepTracers(double dt) {
  for (auto& tr : tracers_) {
    tr.age_s += static_cast<float>(dt);
    double u = 0, v = 0, w = 0, t = cfg_.ambient_c;
    sampleFieldTrilinear(tr.x, tr.y, tr.z, u, v, w, t);
    // Subtle turbulent eddy jitter proportional to speed
    const float turb = 0.06f * static_cast<float>(std::sqrt(u * u + v * v + w * w) + 0.2);
    tr.vx = static_cast<float>(u) + static_cast<float>((nextRand01(rng_) - 0.5) * turb);
    tr.vy = static_cast<float>(v) + static_cast<float>((nextRand01(rng_) - 0.5) * turb);
    tr.vz = static_cast<float>(w) + static_cast<float>((nextRand01(rng_) - 0.5) * turb);
    tr.x += tr.vx * static_cast<float>(dt) * 0.36f;
    tr.y += tr.vy * static_cast<float>(dt) * 0.36f;
    tr.z += tr.vz * static_cast<float>(dt) * 0.36f;
    tr.temp_c += (static_cast<float>(t) - tr.temp_c) * std::min(1.0f, static_cast<float>(8.0 * dt));

    const bool out_bounds = (tr.x < kCaseXMin + 0.02 || tr.x > kCaseXMax - 0.01 ||
                             tr.y < kCaseYMin + 0.02 || tr.y > kCaseYMax - 0.01 ||
                             tr.z < kCaseZMin + 0.01 || tr.z > kCaseZMax - 0.01);
    if (out_bounds || tr.age_s >= tr.max_age_s) {
      respawnTracer(tr);
    }
  }
}

PcAirflowSummary PcAirflowCooling3DSolver::step(double dt_s) {
  const double dt = clampD(dt_s, 1e-4, 0.033);
  time_s_ += dt;
  stepCfdFluid(dt);
  stepThermalConjugate(dt);
  stepTracers(dt);
  updateSummary();

  if (history_.empty() || (time_s_ - history_.back().t_s) >= 0.08) {
    if (history_.size() >= 180u) history_.erase(history_.begin());
    history_.push_back({time_s_, cpu_c_, gpu_c_, vrm_c_, exhaust_air_c_});
  }
  return summary_;
}

void PcAirflowCooling3DSolver::updateSummary() {
  summary_.sim_time_s = time_s_;
  summary_.cpu_temp_c = cpu_c_;
  summary_.gpu_temp_c = gpu_c_;
  summary_.vrm_temp_c = vrm_c_;
  summary_.nvme_temp_c = nvme_c_;
  summary_.exhaust_air_c = exhaust_air_c_;
  summary_.case_static_pressure_pa = case_dp_pa_;
  summary_.total_intake_cfm = intake_cfm_;
  summary_.total_exhaust_cfm = exhaust_cfm_;
  summary_.peak_air_speed_ms = peak_spd_ms_;
  summary_.hot_recirc_pct = hot_recirc_pct_;
  int act = 0;
  for (const auto& f : fans_) if (f.active) ++act;
  summary_.fan_noise_dba = estimateFanNoiseDba(cfg_.intake_rpm, cfg_.exhaust_rpm, act);
  summary_.cpu_throttling = (cpu_c_ >= 92.0);
  summary_.gpu_throttling = (gpu_c_ >= 83.0);

  if (cfg_.preset == PcCoolingPreset::ChokedGlassFront) {
    summary_.preset_name = "Choked Solid-Glass Front ATX (Starved Intake Oven)";
  } else if (cfg_.preset == PcCoolingPreset::NegativeAllExhaust) {
    summary_.preset_name = "Negative Pressure (1 In / 3 Out -- Dust Suction)";
  } else if (cfg_.preset == PcCoolingPreset::TopFrontConflict) {
    summary_.preset_name = cfg_.top_front_intake
                               ? "Noctua Top-Front Intake Mod (Cool Air Fed to CPU!)"
                               : "Top-Front Exhaust Conflict (Stealing Cold Intake Air!)";
  } else if (cfg_.preset == PcCoolingPreset::CloggedDustFilter) {
    summary_.preset_name = "80% Dust-Clogged Front Filter + 500 W GPU Load";
  } else {
    summary_.preset_name = "Balanced Positive-Pressure Mesh ATX (3 In / 2 Out)";
  }

  summary_.pressure_regime = !cfg_.side_glass_closed
                                 ? "OPEN BENCH (0 Pa, Zero Static Ducting)"
                                 : (case_dp_pa_ > 0.6) ? "POSITIVE PRESSURE (+Pa, Dust-Resistant)"
                                 : (case_dp_pa_ < -0.6) ? "NEGATIVE PRESSURE (-Pa, Pulls Dust via PCIe!)"
                                                        : "NEUTRAL PRESSURE (~0 Pa)";

  if (summary_.cpu_throttling || summary_.gpu_throttling) {
    summary_.outcome = "THERMAL THROTTLING ALERT -- HOT RECIRCULATION CHOKING COOLER!";
  } else if (cpu_c_ > 80.0 || gpu_c_ > 76.0) {
    summary_.outcome = "WARM THERMAL LOAD -- INCREASE INTAKE CFM OR CLEAR FRONT FILTER";
  } else {
    summary_.outcome = "OPTIMAL 3D LAMINAR COOLING -- LOW CPU, GPU & VRM TEMPERATURES!";
  }
}

PcThermalSliceMesh PcAirflowCooling3DSolver::buildThermalSliceMesh() const {
  PcThermalSliceMesh m{};
  if (!cfg_.show_thermal_slice) return m;
  const int k_mid = kNz / 2;
  const float amb = static_cast<float>(cfg_.ambient_c);
  m.positions.reserve(static_cast<std::size_t>(kNx * kNy) * 3u);
  m.normals.reserve(static_cast<std::size_t>(kNx * kNy) * 3u);
  m.uvs.reserve(static_cast<std::size_t>(kNx * kNy) * 2u);
  m.colors.reserve(static_cast<std::size_t>(kNx * kNy) * 3u);

  for (int j = 0; j < kNy; ++j) {
    const float v = static_cast<float>(j) / static_cast<float>(kNy - 1);
    const float wy = static_cast<float>(kCaseYMin + v * (kCaseYMax - kCaseYMin));
    for (int i = 0; i < kNx; ++i) {
      const float u = static_cast<float>(i) / static_cast<float>(kNx - 1);
      const float wx = static_cast<float>(kCaseXMin + u * (kCaseXMax - kCaseXMin));
      const float tc = temp_[idx3(i, j, k_mid)];
      float r = 0, g = 0, b = 0;
      thermalColorRgb(tc, amb, r, g, b);
      m.positions.push_back(wx); m.positions.push_back(wy); m.positions.push_back(-0.08f);
      m.normals.push_back(0.0f); m.normals.push_back(0.0f); m.normals.push_back(1.0f);
      m.uvs.push_back(u); m.uvs.push_back(v);
      m.colors.push_back(r); m.colors.push_back(g); m.colors.push_back(b);
    }
  }
  for (int j = 0; j < kNy - 1; ++j) {
    for (int i = 0; i < kNx - 1; ++i) {
      const std::uint32_t a = static_cast<std::uint32_t>(j * kNx + i);
      const std::uint32_t b = a + 1u;
      const std::uint32_t c = a + static_cast<std::uint32_t>(kNx);
      const std::uint32_t d = c + 1u;
      m.indices.push_back(a); m.indices.push_back(b); m.indices.push_back(c);
      m.indices.push_back(b); m.indices.push_back(d); m.indices.push_back(c);
    }
  }
  return m;
}

void PcAirflowCooling3DSolver::buildStreamlineSegments(
    std::vector<float>& out_pos, std::vector<float>& out_col) const {
  out_pos.clear();
  out_col.clear();
  const float amb = static_cast<float>(cfg_.ambient_c);

  // Integrate 36 crisp 3D wind-tunnel streamlines seeded across the front intake plane (+X) & GPU zone!
  constexpr int kSteps = 22;
  const double ds = 0.042;
  for (int sy = 0; sy < 9; ++sy) {
    for (int sz = 0; sz < 4; ++sz) {
      double px = kCaseXMax - 0.04;
      double py = 0.24 + static_cast<double>(sy) * 0.11;
      double pz = -0.14 + static_cast<double>(sz) * 0.095;
      for (int st = 0; st < kSteps; ++st) {
        double u = 0, v = 0, w = 0, t0 = cfg_.ambient_c;
        sampleFieldTrilinear(px, py, pz, u, v, w, t0);
        const double spd = std::sqrt(u * u + v * v + w * w);
        if (spd < 0.08) break;
        const double nx = px + (u / spd) * ds;
        const double ny = py + (v / spd) * ds;
        const double nz = pz + (w / spd) * ds;
        if (nx < kCaseXMin || nx > kCaseXMax || ny < kCaseYMin || ny > kCaseYMax || nz < kCaseZMin || nz > kCaseZMax) break;
        double u1 = 0, v1 = 0, w1 = 0, t1 = cfg_.ambient_c;
        sampleFieldTrilinear(nx, ny, nz, u1, v1, w1, t1);
        float r0 = 0, g0 = 0, b0 = 0, r1 = 0, g1 = 0, b1 = 0;
        thermalColorRgb(static_cast<float>(t0), amb, r0, g0, b0);
        thermalColorRgb(static_cast<float>(t1), amb, r1, g1, b1);
        out_pos.push_back(static_cast<float>(px)); out_pos.push_back(static_cast<float>(py)); out_pos.push_back(static_cast<float>(pz));
        out_pos.push_back(static_cast<float>(nx)); out_pos.push_back(static_cast<float>(ny)); out_pos.push_back(static_cast<float>(nz));
        out_col.push_back(r0); out_col.push_back(g0); out_col.push_back(b0);
        out_col.push_back(r1); out_col.push_back(g1); out_col.push_back(b1);
        px = nx; py = ny; pz = nz;
      }
    }
  }
}

std::string PcAirflowCooling3DSolver::statusJson() const {
  char buf[768];
  std::snprintf(
      buf, sizeof(buf),
      "{\"sim_time_s\":%.2f,\"preset_name\":\"%s\",\"pressure_regime\":\"%s\",\"outcome\":\"%s\","
      "\"cpu_temp_c\":%.1f,\"gpu_temp_c\":%.1f,\"vrm_temp_c\":%.1f,\"nvme_temp_c\":%.1f,"
      "\"exhaust_air_c\":%.1f,\"case_static_pressure_pa\":%.2f,\"total_intake_cfm\":%.1f,"
      "\"total_exhaust_cfm\":%.1f,\"peak_air_speed_ms\":%.2f,\"hot_recirc_pct\":%.1f,"
      "\"fan_noise_dba\":%.1f,\"cpu_throttling\":%s,\"gpu_throttling\":%s}",
      summary_.sim_time_s, summary_.preset_name.c_str(), summary_.pressure_regime.c_str(),
      summary_.outcome.c_str(), summary_.cpu_temp_c, summary_.gpu_temp_c, summary_.vrm_temp_c,
      summary_.nvme_temp_c, summary_.exhaust_air_c, summary_.case_static_pressure_pa,
      summary_.total_intake_cfm, summary_.total_exhaust_cfm, summary_.peak_air_speed_ms,
      summary_.hot_recirc_pct, summary_.fan_noise_dba,
      summary_.cpu_throttling ? "true" : "false", summary_.gpu_throttling ? "true" : "false");
  return std::string(buf);
}

std::string PcAirflowCooling3DSolver::historyJson() const {
  std::string out = "{\"t\":[";
  for (std::size_t i = 0; i < history_.size(); ++i) {
    if (i) out.push_back(',');
    char b[24]; std::snprintf(b, sizeof(b), "%.2f", history_[i].t_s); out += b;
  }
  out += "],\"cpu\":[";
  for (std::size_t i = 0; i < history_.size(); ++i) {
    if (i) out.push_back(',');
    char b[24]; std::snprintf(b, sizeof(b), "%.1f", history_[i].cpu_c); out += b;
  }
  out += "],\"gpu\":[";
  for (std::size_t i = 0; i < history_.size(); ++i) {
    if (i) out.push_back(',');
    char b[24]; std::snprintf(b, sizeof(b), "%.1f", history_[i].gpu_c); out += b;
  }
  out += "],\"vrm\":[";
  for (std::size_t i = 0; i < history_.size(); ++i) {
    if (i) out.push_back(',');
    char b[24]; std::snprintf(b, sizeof(b), "%.1f", history_[i].vrm_c); out += b;
  }
  out += "]}";
  return out;
}

}  // namespace ms
