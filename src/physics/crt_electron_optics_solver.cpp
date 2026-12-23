// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/crt_electron_optics_solver.h"

#include <algorithm>
#include <cmath>

namespace ms {

namespace {

// Exact NIST CODATA 2022 SI fundamental constants
constexpr double kSpeedOfLight = 299792458.0;            // m/s
constexpr double kElementaryCharge = 1.602176634e-19;    // C
constexpr double kElectronMass = 9.1093837139e-31;       // kg
constexpr double kBoltzmannK = 1.380649e-23;             // J/K
constexpr double kVacuumPermittivity = 8.8541878188e-12; // F/m
constexpr double kAtmPressurePa = 101325.0;              // Pa

}  // namespace

CrtBeamResult simulateCrtElectronBeam(
    const CrtTubeSpec& tube,
    double yoke_bx_tesla,
    double yoke_by_tesla,
    int n_steps) noexcept {
  CrtBeamResult res{};

  // 1. Richardson-Dushman thermionic emission current density J_RD [A/m^2]
  const double T = std::max(300.0, tube.cathode_temp_k);
  const double work_j = std::max(0.1, tube.work_function_ev) * kElementaryCharge;
  const double exponent = -work_j / (kBoltzmannK * T);
  const double j_rd = tube.richardson_a_a_m2k2 * T * T * std::exp(std::max(-200.0, exponent));
  res.richardson_current_a = j_rd * std::max(1e-10, tube.emitting_area_m2);

  // 2. Child-Langmuir space-charge limited current density J_CL [A/m^2]
  const double v_grid = std::max(0.0, tube.wehnelt_grid_v);
  const double d_gap = std::max(1e-5, tube.cathode_grid_gap_m);
  const double j_cl = (4.0 / 9.0) * kVacuumPermittivity *
                      std::sqrt((2.0 * kElementaryCharge) / kElectronMass) *
                      std::pow(v_grid, 1.5) / (d_gap * d_gap);
  res.space_charge_limit_a = j_cl * std::max(1e-10, tube.emitting_area_m2);

  // Actual beam current is bounded by both thermionic supply and space-charge extraction
  res.actual_beam_current_a = std::min(res.richardson_current_a, res.space_charge_limit_a);

  // 3. Relativistic electron velocity after anode acceleration:
  //    gamma = 1 + e * V_anode / (m_e * c^2)
  const double v_anode = std::max(100.0, tube.anode_voltage_v);
  const double rest_energy_j = kElectronMass * kSpeedOfLight * kSpeedOfLight;
  res.lorentz_gamma = 1.0 + (kElementaryCharge * v_anode) / rest_energy_j;
  res.relativistic_beta = std::sqrt(std::max(0.0, 1.0 - 1.0 / (res.lorentz_gamma * res.lorentz_gamma)));
  res.electron_speed_m_s = res.relativistic_beta * kSpeedOfLight;

  // 4. 3D Relativistic Boris Pusher through the magnetic deflection yoke to phosphor screen
  //    F = q * (v x B), q = -e, relativistic momentum p = gamma * m_e * v (|v| conserved in pure B!)
  const int steps = std::clamp(n_steps, 20, 2000);
  const double total_time_est = (tube.screen_z_m / std::max(1.0, res.electron_speed_m_s)) * 1.45;
  const double dt = total_time_est / static_cast<double>(steps);
  const double q_over_gamma_m = -kElementaryCharge / (res.lorentz_gamma * kElectronMass);

  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = res.electron_speed_m_s;

  res.trajectory.reserve(static_cast<std::size_t>(steps + 2));
  res.trajectory.push_back({x, y, z});

  const double yoke_end_z = tube.yoke_start_z_m + tube.yoke_length_m;

  for (int i = 0; i < steps; ++i) {
    // Magnetic field active inside the deflection yoke window [yoke_start_z, yoke_end_z]
    const bool in_yoke = (z >= tube.yoke_start_z_m && z <= yoke_end_z);
    const double bx = in_yoke ? yoke_bx_tesla : 0.0;
    const double by = in_yoke ? yoke_by_tesla : 0.0;
    const double bz = 0.0;

    // Relativistic Boris rotation: t_vec = (q * dt / (2 * gamma * m_e)) * B
    const double tx = 0.5 * q_over_gamma_m * dt * bx;
    const double ty = 0.5 * q_over_gamma_m * dt * by;
    const double tz = 0.5 * q_over_gamma_m * dt * bz;
    const double t2 = tx * tx + ty * ty + tz * tz;
    const double sx = (2.0 * tx) / (1.0 + t2);
    const double sy = (2.0 * ty) / (1.0 + t2);
    const double sz = (2.0 * tz) / (1.0 + t2);

    // v' = v + v x t
    const double vpx = vx + (vy * tz - vz * ty);
    const double vpy = vy + (vz * tx - vx * tz);
    const double vpz = vz + (vx * ty - vy * tx);

    // v_new = v + v' x s
    vx = vx + (vpy * sz - vpz * sy);
    vy = vy + (vpz * sx - vpx * sz);
    vz = vz + (vpx * sy - vpy * sx);

    const double prev_x = x, prev_y = y, prev_z = z;
    x += vx * dt;
    y += vy * dt;
    z += vz * dt;

    if (z >= tube.screen_z_m && vz > 0.0) {
      // Exact linear intersection with phosphor screen plane z = screen_z_m
      const double alpha = (tube.screen_z_m - prev_z) / std::max(1e-12, z - prev_z);
      x = prev_x + alpha * (x - prev_x);
      y = prev_y + alpha * (y - prev_y);
      z = tube.screen_z_m;
      res.trajectory.push_back({x, y, z});
      break;
    }
    res.trajectory.push_back({x, y, z});
    if (z < 0.0 || std::abs(x) > tube.screen_half_width_m * 2.5 || std::abs(y) > tube.screen_half_height_m * 2.5) {
      break;
    }
  }

  res.landing_x_m = x;
  res.landing_y_m = y;
  res.hit_phosphor_screen = (std::abs(z - tube.screen_z_m) < 1e-4) &&
                            (std::abs(x) <= tube.screen_half_width_m) &&
                            (std::abs(y) <= tube.screen_half_height_m);

  // 5. Beam power & P22 phosphor luminous output
  res.beam_power_w = res.actual_beam_current_a * v_anode;
  res.phosphor_luminous_flux_lm = res.hit_phosphor_screen ? (res.beam_power_w * tube.phosphor_efficacy_lm_w) : 0.0;

  // 6. Evacuated glass faceplate atmospheric bending stress (clamped rectangular plate Roark coeff beta ~ 0.308)
  const double short_span = 2.0 * std::min(tube.screen_half_width_m, tube.screen_half_height_m);
  const double h_glass = std::max(0.002, tube.faceplate_thickness_m);
  res.vacuum_faceplate_stress_mpa = (0.308 * kAtmPressurePa * short_span * short_span / (h_glass * h_glass)) * 1e-6;

  return res;
}

}  // namespace ms
