// SPDX-License-Identifier: AGPL-3.0-only
// Material Simulator 7.0 — Track 7: Working 3D Electrophysical & Quantum Devices Studio
//   1. 3D Induction / BLDC Electric Motor Cutaway (Rotating Stator Field, Rotor Slip, Insulation Breakdown)
//   2. 3D Fiber Laser Cutting & BGA Soldering Iron (Marangoni Melt Pool, Young-Laplace Capillary Meniscus, HAZ)
//   3. 3D Silicon MOSFET / p-n Solar Junction (Drift-Diffusion Carriers, Quantum Tunneling, Thermal Runaway)
//   4. 3D YBCO High-Tc Superconductor Meissner Levitation & Flux Pinning (Tc = 92 K -> Quench Collapse!)
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class QuantumDeviceMode : std::uint8_t {
  ElectricMotor3D = 0,
  LaserCutSolder3D = 1,
  MosfetSolar3D = 2,
  SuperconductorMeissner3D = 3,
};

struct DeviceFieldNode3D {
  int kind = 0;  // 0=stator/body, 1=rotor/carrier/spark, 2=flux/melt/channel
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double intensity = 0.0;
  double temp_k = 300.0;
};

struct EmLaserQuantumConfig {
  QuantumDeviceMode mode = QuantumDeviceMode::ElectricMotor3D;
  double drive_param = 400.0;     // Motor: freq/voltage; Laser: power [W]; MOSFET: Vgs [V]*100; YBCO: T [K]
  double load_or_field = 65.0;    // Motor: load torque [Nm]; Laser: speed [mm/s]; MOSFET: Vds; YBCO: B [mT]
  bool fault_or_quench = false;   // Locked rotor / Over-power / Thermal runaway / LN2 boil-off quench
};

struct EmLaserQuantumSummary {
  double sim_time_s = 0.0;
  double rotor_rpm = 1440.0;
  double sync_rpm = 1500.0;
  double em_torque_nm = 42.0;
  double peak_temp_c = 75.0;
  double melt_depth_mm = 0.0;
  double capillary_pressure_pa = 0.0;
  double drain_current_ma = 0.0;
  double tunnel_current_ua = 0.0;
  double levitation_gap_mm = 0.0;
  double meissner_shield_01 = 0.0;
  double modal_freq_hz = 120.0;
  double fracture_impulse = 0.0;
  bool breakdown_or_quench = false;
  std::string status = "DEVICE NOMINAL";
};

class EmLaserQuantum3DSolver {
 public:
  explicit EmLaserQuantum3DSolver(const EmLaserQuantumConfig& cfg = {});

  void configure(const EmLaserQuantumConfig& cfg);
  void reset();
  EmLaserQuantumSummary step(double dt_s);

  [[nodiscard]] const EmLaserQuantumConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const EmLaserQuantumSummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::vector<DeviceFieldNode3D>& nodes() const noexcept { return nodes_; }
  [[nodiscard]] std::string statusJson() const;

  // Exact Analytical Verification Formulas (V&V 5.0 VV-91..VV-95)
  [[nodiscard]] static double analyticalSyncRpm(double freq_hz, int poles) noexcept;
  [[nodiscard]] static double analyticalLaserMeltDepthMm(
      double power_w, double absorptivity, double speed_m_s, double rho_cp_j_m3k, double delta_t_k) noexcept;
  [[nodiscard]] static double analyticalYoungLaplacePa(double surface_tension_n_m, double radius_m) noexcept;
  [[nodiscard]] static double analyticalMosfetSatCurrentMa(
      double mu_cox_ua_v2, double w_over_l, double v_gs, double v_th) noexcept;
  [[nodiscard]] static double analyticalLondonDepthNm(double temp_k, double tc_k = 92.0, double lambda0_nm = 150.0) noexcept;

 private:
  void rebuildNodes();

  EmLaserQuantumConfig cfg_{};
  EmLaserQuantumSummary summary_{};
  std::vector<DeviceFieldNode3D> nodes_;
  double time_s_ = 0.0;
  double rotor_angle_rad_ = 0.0;
  double winding_temp_c_ = 45.0;
  double sc_temp_k_ = 77.0;
};

[[nodiscard]] QuantumDeviceMode parseQuantumDeviceMode(std::string_view name) noexcept;

}  // namespace ms
