// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <string_view>
#include <vector>

namespace ms {

enum class WorkingDeviceV4Mode : std::uint8_t {
  IceCylinderCranktrain = 0, // Wiebe combustion + cylinder pressure + conrod fatigue + Reynolds journal bearing oil film!
  EmMotorRailgun = 1,        // Maxwell eddy currents + Joule heat + magnetostriction hum + Lorentz railgun force!
  CrtV4ShadowMaskScope = 2,  // 3-gun CRT TV + oscilloscope + shadow-mask thermal doming + P22 persistence!
  TokamakTungstenDivertor = 3,// Mini-Tokamak MHD beta confinement + divertor heat flux + tungsten melting/ablation!
};

struct DeviceV4Part3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double sx = 0.05, sy = 0.05, sz = 0.05;
  double temp_k = 300.0;
  double field_val = 0.0;  // Stress / B-field / Plasma beta / Phosphor luminance
  int role = 0;            // 0=structure, 1=moving/plasma/beam, 2=hot-zone/oil/coil
};

struct WorkingDeviceV4Config {
  WorkingDeviceV4Mode mode = WorkingDeviceV4Mode::IceCylinderCranktrain;
  double drive_param = 4800.0;   // ICE RPM OR Railgun kA OR CRT kV OR Tokamak B_t [T*1000]
  double load_param = 1.0;       // ICE boost/phi OR EM freq/load OR CRT beam mA OR Plasma heating MW
};

struct WorkingDeviceV4Summary {
  double sim_time_s = 0.0;
  // ICE Cylinder & Reynolds Bearing
  double crank_angle_deg = 0.0;
  double cyl_pressure_bar = 1.0;
  double gas_temp_k = 350.0;
  double conrod_stress_mpa = 0.0;
  double oil_film_hmin_um = 6.0;      // Reynolds hydrodynamic journal bearing minimum oil film [um]!
  // EM Motor / Railgun
  double lorentz_force_kn = 0.0;
  double muzzle_vel_m_s = 0.0;
  double eddy_loss_kw = 0.0;
  double magnetostriction_db = 0.0;
  // CRT 4.0 Shadow Mask
  double mask_doming_um = 0.0;
  double color_purity_err_um = 0.0;
  // Tokamak Tungsten Divertor
  double plasma_beta_pct = 0.0;
  double divertor_flux_mw_m2 = 0.0;
  double tungsten_temp_k = 600.0;
  double ablation_um_s = 0.0;
  bool limit_exceeded = false;
};

[[nodiscard]] WorkingDeviceV4Mode parseWorkingDeviceV4Mode(std::string_view name) noexcept;

/// Working Physical Devices 4.0:
/// Fully coupled multiphysics machines — ICE Cylinder + Reynolds Oil Film, EM Motor/Railgun,
/// CRT 4.0 Shadow-Mask Thermal Doming + Oscilloscope, and Mini-Tokamak Tungsten Divertor.
class WorkingDevicesV4Solver {
 public:
  explicit WorkingDevicesV4Solver(const WorkingDeviceV4Config& cfg = {});

  void configure(const WorkingDeviceV4Config& cfg);
  void reset();
  [[nodiscard]] WorkingDeviceV4Summary step(double dt_s);

  [[nodiscard]] const WorkingDeviceV4Config& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<DeviceV4Part3D>& parts() const noexcept { return parts_; }
  [[nodiscard]] const WorkingDeviceV4Summary& lastSummary() const noexcept { return summary_; }

 private:
  void evaluate();

  WorkingDeviceV4Config cfg_;
  double time_s_ = 0.0;
  std::vector<DeviceV4Part3D> parts_;
  WorkingDeviceV4Summary summary_{};
};

}  // namespace ms
