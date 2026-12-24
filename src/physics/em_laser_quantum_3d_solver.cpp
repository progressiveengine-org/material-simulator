// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/em_laser_quantum_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace ms {

QuantumDeviceMode parseQuantumDeviceMode(std::string_view name) noexcept {
  if (name == "laser" || name == "solder" || name == "bga") return QuantumDeviceMode::LaserCutSolder3D;
  if (name == "mosfet" || name == "solar" || name == "pn") return QuantumDeviceMode::MosfetSolar3D;
  if (name == "ybco" || name == "meissner" || name == "superconductor") return QuantumDeviceMode::SuperconductorMeissner3D;
  return QuantumDeviceMode::ElectricMotor3D;
}

double EmLaserQuantum3DSolver::analyticalSyncRpm(double freq_hz, int poles) noexcept {
  return (120.0 * std::max(1.0, freq_hz)) / static_cast<double>(std::max(2, poles));
}

double EmLaserQuantum3DSolver::analyticalLaserMeltDepthMm(
    double power_w, double absorptivity, double speed_m_s, double rho_cp_j_m3k, double delta_t_k) noexcept {
  // Rosenthal / Hann scaling keyhole depth: d = sqrt((eta * P) / (pi * v * rho*Cp * dT))
  const double num = std::max(1.0, absorptivity * power_w);
  const double den = 3.14159265358979323846 * std::max(0.002, speed_m_s) * std::max(1e5, rho_cp_j_m3k) * std::max(100.0, delta_t_k);
  return std::sqrt(num / den) * 1000.0;
}

double EmLaserQuantum3DSolver::analyticalYoungLaplacePa(double surface_tension_n_m, double radius_m) noexcept {
  // Spherical solder meniscus: delta P = 2 * gamma / R
  return (2.0 * std::max(1e-4, surface_tension_n_m)) / std::max(1e-6, radius_m);
}

double EmLaserQuantum3DSolver::analyticalMosfetSatCurrentMa(
    double mu_cox_ua_v2, double w_over_l, double v_gs, double v_th) noexcept {
  if (v_gs <= v_th) return 0.0;
  const double ov = v_gs - v_th;
  // I_DS = 0.5 * mu_n * Cox * (W/L) * (Vgs - Vth)^2  [converted uA -> mA]
  return 0.5 * mu_cox_ua_v2 * w_over_l * ov * ov * 1.0e-3;
}

double EmLaserQuantum3DSolver::analyticalLondonDepthNm(double temp_k, double tc_k, double lambda0_nm) noexcept {
  if (temp_k >= tc_k * 0.999) return 1.0e6;
  const double ratio = std::clamp(temp_k / std::max(1.0, tc_k), 0.0, 0.999);
  return lambda0_nm / std::sqrt(std::max(1e-6, 1.0 - std::pow(ratio, 4.0)));
}

EmLaserQuantum3DSolver::EmLaserQuantum3DSolver(const EmLaserQuantumConfig& cfg) {
  configure(cfg);
}

void EmLaserQuantum3DSolver::configure(const EmLaserQuantumConfig& cfg) {
  cfg_ = cfg;
  reset();
}

void EmLaserQuantum3DSolver::reset() {
  time_s_ = 0.0;
  rotor_angle_rad_ = 0.0;
  winding_temp_c_ = 45.0;
  sc_temp_k_ = (cfg_.mode == QuantumDeviceMode::SuperconductorMeissner3D)
      ? std::clamp(cfg_.drive_param, 40.0, 140.0)
      : 77.0;
  summary_ = {};
  rebuildNodes();
}

void EmLaserQuantum3DSolver::rebuildNodes() {
  nodes_.clear();
  for (int i = 0; i < 64; ++i) {
    DeviceFieldNode3D n{};
    n.kind = i % 3;
    nodes_.push_back(n);
  }
}

EmLaserQuantumSummary EmLaserQuantum3DSolver::step(double dt_s) {
  const double dt = std::clamp(dt_s, 0.002, 0.06);
  time_s_ += dt;
  double impulse = 0.0;

  if (cfg_.mode == QuantumDeviceMode::ElectricMotor3D) {
    const double freq_hz = std::clamp(cfg_.drive_param * 0.125, 10.0, 120.0);  // 400 -> 50 Hz
    const double sync_rpm = analyticalSyncRpm(freq_hz, 4);
    const double slip = cfg_.fault_or_quench ? 1.0 : std::clamp(0.015 + cfg_.load_or_field * 0.00075, 0.01, 0.45);
    const double rotor_rpm = sync_rpm * (1.0 - slip);
    // Steinmetz induction torque curve: T ~ 2*Tmax / (s/sm + sm/s)
    const double sm = 0.16;
    const double t_max = 165.0;
    const double torque = (2.0 * t_max) / (slip / sm + sm / std::max(0.005, slip));
    const double i_sq_loss_w = cfg_.fault_or_quench ? 4800.0 : (180.0 + 2600.0 * slip * slip);
    const double cooling_w = (12.0 + 0.015 * rotor_rpm) * (winding_temp_c_ - 25.0);
    winding_temp_c_ = std::clamp(winding_temp_c_ + ((i_sq_loss_w - cooling_w) / 360.0) * dt * 14.0, 25.0, 320.0);
    rotor_angle_rad_ += (rotor_rpm / 60.0) * 6.2831853 * dt * 0.08;

    const bool breakdown = (winding_temp_c_ > 180.0);
    if (breakdown) impulse = 0.45;

    // Position stator poles, spinning rotor bars, and rotating B-field flux arrows
    for (std::size_t i = 0; i < nodes_.size(); ++i) {
      auto& n = nodes_[i];
      if (i < 16) {
        const double a = static_cast<double>(i) * (6.2831853 / 16.0);
        n.kind = 0; n.x = 0.34 * std::cos(a); n.y = 0.34 * std::sin(a); n.z = 0.0;
        n.intensity = 0.5 + 0.5 * std::sin(a * 2.0 - time_s_ * 6.283 * 1.5);
        n.temp_k = winding_temp_c_ + 273.15;
      } else if (i < 36) {
        const double a = rotor_angle_rad_ + static_cast<double>(i - 16) * (6.2831853 / 20.0);
        n.kind = 1; n.x = 0.21 * std::cos(a); n.y = 0.21 * std::sin(a); n.z = 0.0;
        n.intensity = slip;
        n.temp_k = winding_temp_c_ + 273.15 + 35.0 * slip;
      } else {
        const double a = time_s_ * 5.0 + static_cast<double>(i - 36) * 0.22;
        const double r = 0.10 + 0.18 * (static_cast<double>(i % 5) / 4.0);
        n.kind = 2; n.x = r * std::cos(a); n.y = r * std::sin(a); n.z = ((i % 2 == 0) ? 0.14 : -0.14);
        n.intensity = breakdown ? 1.0 : 0.7;
        n.temp_k = breakdown ? 1600.0 : 400.0;
      }
    }
    summary_.sync_rpm = sync_rpm;
    summary_.rotor_rpm = rotor_rpm;
    summary_.em_torque_nm = torque;
    summary_.peak_temp_c = winding_temp_c_;
    summary_.breakdown_or_quench = breakdown;
    summary_.modal_freq_hz = freq_hz * 2.0;
    summary_.status = breakdown ? "CLASS-H INSULATION BREAKDOWN (>180 C ARC!)" :
                     (cfg_.fault_or_quench ? "LOCKED ROTOR OVERCURRENT HEATING" : "3-PHASE INDUCTION ROTOR NOMINAL");
  } else if (cfg_.mode == QuantumDeviceMode::LaserCutSolder3D) {
    const double power_w = std::clamp(cfg_.drive_param * 4.0, 50.0, 6000.0);  // 400 -> 1600 W fiber laser
    const double speed_m_s = std::clamp(cfg_.load_or_field * 0.001, 0.005, 0.25);
    const double depth_mm = analyticalLaserMeltDepthMm(power_w, 0.42, speed_m_s, 3.8e6, 1500.0);
    const double cap_pa = analyticalYoungLaplacePa(0.48, 0.00035);  // SAC305 BGA solder ball R=350 um
    const double beam_x = -0.35 + std::fmod(time_s_ * 0.28, 0.70);
    const double peak_t = std::min(3400.0, 260.0 + power_w * 0.95 + (cfg_.fault_or_quench ? 800.0 : 0.0));

    for (std::size_t i = 0; i < nodes_.size(); ++i) {
      auto& n = nodes_[i];
      if (i < 32) {
        const double u = (static_cast<double>(i) / 31.0 - 0.5) * 0.80;
        n.kind = 0; n.x = u; n.y = -0.04; n.z = ((i % 4) - 1.5) * 0.08;
        const double d = std::abs(u - beam_x);
        n.temp_k = 300.0 + (peak_t - 300.0) * std::exp(-d * d * 42.0);
        n.intensity = std::clamp((n.temp_k - 800.0) / 2000.0, 0.0, 1.0);
      } else {
        // Ejected keyhole sparks & molten dross
        const double ph = time_s_ * 7.5 + static_cast<double>(i) * 0.65;
        const double t_life = std::fmod(ph, 1.0);
        n.kind = 1;
        n.x = beam_x - 0.25 * t_life;
        n.y = 0.02 + 0.28 * t_life - 0.35 * t_life * t_life;
        n.z = 0.16 * std::sin(static_cast<double>(i) * 2.1) * t_life;
        n.temp_k = 2400.0 * (1.0 - 0.45 * t_life);
        n.intensity = 1.0 - 0.5 * t_life;
      }
    }
    summary_.melt_depth_mm = depth_mm;
    summary_.capillary_pressure_pa = cap_pa;
    summary_.peak_temp_c = peak_t - 273.15;
    summary_.breakdown_or_quench = (depth_mm > 3.5);
    summary_.modal_freq_hz = 2150.0;
    summary_.status = (depth_mm > 3.5) ? "FULL KEYHOLE LASER THROUGH-CUT" : "MARANGONI MELT POOL / BGA REFLOW";
  } else if (cfg_.mode == QuantumDeviceMode::MosfetSolar3D) {
    const double vgs = std::clamp(cfg_.drive_param * 0.01, 0.0, 10.0);  // 400 -> 4.0 V
    const double vth = 1.2;
    const double ids_ma = analyticalMosfetSatCurrentMa(180.0, 40.0, vgs, vth);
    // Fowler-Nordheim gate oxide quantum tunneling current [uA]
    const double e_ox_mv_cm = vgs / 0.00025;  // 2.5 nm gate oxide
    const double tunnel_ua = (vgs > 0.5) ? (0.04 * e_ox_mv_cm * e_ox_mv_cm * std::exp(-65.0 / std::max(1.0, e_ox_mv_cm))) : 0.0;
    const double p_diss_w = (ids_ma * 1.0e-3) * std::clamp(cfg_.load_or_field * 0.15, 0.5, 25.0);
    const double tj_c = std::min(320.0, 28.0 + p_diss_w * 85.0 + (cfg_.fault_or_quench ? 160.0 : 0.0));
    const bool runaway = (tj_c > 175.0);
    if (runaway) impulse = 0.35;

    for (std::size_t i = 0; i < nodes_.size(); ++i) {
      auto& n = nodes_[i];
      const double drift = std::fmod(time_s_ * (0.4 + 0.06 * ids_ma) + static_cast<double>(i) * 0.07, 1.0);
      n.kind = (i < 32) ? 1 : 2;  // 1=electrons drifting S->D, 2=holes/photons
      n.x = -0.35 + drift * 0.70;
      n.y = (i < 32) ? (0.04 + 0.02 * std::sin(i * 1.7)) : (-0.08 + 0.05 * std::cos(i * 1.3));
      n.z = ((static_cast<double>(i % 8) / 7.0) - 0.5) * 0.42;
      n.intensity = std::clamp(ids_ma / 40.0, 0.15, 1.0);
      n.temp_k = tj_c + 273.15;
    }
    summary_.drain_current_ma = ids_ma;
    summary_.tunnel_current_ua = tunnel_ua;
    summary_.peak_temp_c = tj_c;
    summary_.breakdown_or_quench = runaway;
    summary_.modal_freq_hz = 1600.0;
    summary_.status = runaway ? "MOSFET THERMAL RUNAWAY (>175 C JUNCTION)" :
                     (vgs > vth ? "INVERSION CHANNEL ACTIVE (DRIFT-DIFFUSION)" : "SUBTHRESHOLD CUTOFF / QUANTUM TUNNELING");
  } else {
    // 3D YBCO High-Tc Superconductor Meissner Levitation & Flux Pinning (Tc = 92 K)
    constexpr double kTc = 92.0;
    if (cfg_.fault_or_quench) {
      sc_temp_k_ = std::min(140.0, sc_temp_k_ + 18.0 * dt);
    } else {
      sc_temp_k_ = std::clamp(cfg_.drive_param, 40.0, 140.0);
    }
    const double london_nm = analyticalLondonDepthNm(sc_temp_k_, kTc, 150.0);
    const bool superconducting = (sc_temp_k_ < kTc);
    const double shield = superconducting ? std::clamp(1.0 - std::pow(sc_temp_k_ / kTc, 4.0), 0.0, 1.0) : 0.0;
    const double gap_mm = superconducting
        ? (18.0 * shield * std::clamp(cfg_.load_or_field / 200.0, 0.25, 1.6) + 1.2 * std::sin(time_s_ * 6.5))
        : 0.0;
    if (!superconducting && summary_.levitation_gap_mm > 1.0) impulse = 0.65;

    for (std::size_t i = 0; i < nodes_.size(); ++i) {
      auto& n = nodes_[i];
      const double a = static_cast<double>(i) * (6.2831853 / 32.0);
      if (i < 32) {
        // Expelled magnetic flux lines bending AROUND YBCO when superconducting, penetrating when quenched!
        const double r = superconducting ? (0.24 + 0.08 * std::sin(time_s_ * 3.0 + a)) : (0.04 + 0.14 * (i % 4) / 3.0);
        n.kind = 2;
        n.x = r * std::cos(a);
        n.y = -0.10 + 0.015 * gap_mm + 0.06 * std::sin(a * 3.0);
        n.z = r * std::sin(a);
        n.intensity = superconducting ? shield : 0.25;
        n.temp_k = sc_temp_k_;
      } else {
        // YBCO superconducting vortex pinning ring floating at gap_mm
        n.kind = 1;
        n.x = 0.16 * std::cos(a + time_s_ * 0.8);
        n.y = 0.04 + gap_mm * 0.012;
        n.z = 0.16 * std::sin(a + time_s_ * 0.8);
        n.intensity = shield;
        n.temp_k = sc_temp_k_;
      }
    }
    summary_.levitation_gap_mm = gap_mm;
    summary_.meissner_shield_01 = shield;
    summary_.peak_temp_c = sc_temp_k_ - 273.15;
    summary_.breakdown_or_quench = !superconducting;
    summary_.modal_freq_hz = superconducting ? 440.0 : 180.0;
    summary_.status = superconducting
        ? "MEISSNER EXPULSION & QUANTUM FLUX PINNING (T < 92 K)"
        : "SUPERCONDUCTOR QUENCHED (T >= 92 K — LEVITATION LOST!)";
    (void)london_nm;
  }

  summary_.sim_time_s = time_s_;
  summary_.fracture_impulse = impulse;
  return summary_;
}

std::string EmLaserQuantum3DSolver::statusJson() const {
  char buf[896];
  std::snprintf(
      buf,
      sizeof(buf),
      "{\"mode\":%d,\"rotor_rpm\":%.0f,\"sync_rpm\":%.0f,\"torque_nm\":%.1f,"
      "\"peak_temp_c\":%.1f,\"melt_depth_mm\":%.2f,\"capillary_pa\":%.0f,"
      "\"ids_ma\":%.2f,\"tunnel_ua\":%.3f,\"levitation_mm\":%.1f,\"meissner\":%.2f,"
      "\"modal_freq_hz\":%.1f,\"fracture_impulse\":%.3f,\"quench_or_fault\":%s,\"status\":\"%s\"}",
      static_cast<int>(cfg_.mode),
      summary_.rotor_rpm,
      summary_.sync_rpm,
      summary_.em_torque_nm,
      summary_.peak_temp_c,
      summary_.melt_depth_mm,
      summary_.capillary_pressure_pa,
      summary_.drain_current_ma,
      summary_.tunnel_current_ua,
      summary_.levitation_gap_mm,
      summary_.meissner_shield_01,
      summary_.modal_freq_hz,
      summary_.fracture_impulse,
      summary_.breakdown_or_quench ? "true" : "false",
      summary_.status.c_str());
  return std::string(buf);
}

}  // namespace ms
