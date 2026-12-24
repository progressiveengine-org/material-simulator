// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <string_view>
#include <vector>

namespace ms {

enum class DevicesV3Mode : std::uint8_t {
  XrayRadiographyTube = 0, // Real X-Ray tube: Kramers bremsstrahlung + W K-alpha + Beer-Lambert 3D crack attenuation!
  CrtV3VacuumImplosion = 1,// Working CRT TV 3.0: live raster + flyback thermal runaway + glass vacuum implosion!
  BusbarShortCircuit = 2,  // High-current 3-phase short-circuit Lorentz busbar rupture + railgun arc erosion
};

struct DeviceElement3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double sx = 0.04, sy = 0.04, sz = 0.04;
  double intensity = 0.5;   // X-ray transmission [0..1] OR stress/temperature normalized
  double temp_k = 300.0;
  int role = 0;             // 0=detector/glass/busbar, 1=flaw/beam/arc, 2=emitter/anode
};

struct DevicesV3Config {
  DevicesV3Mode mode = DevicesV3Mode::XrayRadiographyTube;
  double kv_or_ka = 120.0;      // X-ray tube voltage [40..250 kV] OR short-circuit current [10..150 kA]
  double thick_or_strike = 24.0;// Inspected steel thickness [mm] OR CRT strike energy [J]
  int target_z = 26;            // Inspected material atomic number Z (13=Al, 26=Fe, 82=Pb)
};

struct DevicesV3Summary {
  double sim_time_s = 0.0;
  // X-Ray Radiography
  double photon_peak_kev = 120.0;
  double mu_linear_cm1 = 0.0;         // Linear attenuation coeff mu [1/cm]
  double transmission_pct = 0.0;      // Beer-Lambert I/I0 [%] through solid section
  double flaw_contrast_pct = 0.0;     // Signal contrast boost over hidden internal crack [%]
  // CRT 3.0 Implosion
  double vacuum_delta_p_kpa = 101.3;
  double shard_peak_vel_m_s = 0.0;
  bool implosion_triggered = false;
  // Busbar Short-Circuit
  double lorentz_force_kn_m = 0.0;    // F/L = (mu0 / 2*pi) * I^2 / d [kN/m]
  double busbar_deflection_mm = 0.0;
  double busbar_temp_k = 300.0;
  bool busbar_ruptured = false;
};

[[nodiscard]] DevicesV3Mode parseDevicesV3Mode(std::string_view name) noexcept;

/// Working Physical Devices & Electronics 3.0 (Real X-Ray Radiography, CRT Implosion & Short-Circuit Busbars).
class DevicesXrayCrt3Solver {
 public:
  explicit DevicesXrayCrt3Solver(const DevicesV3Config& cfg = {});

  void configure(const DevicesV3Config& cfg);
  void reset();
  [[nodiscard]] DevicesV3Summary step(double dt_s);

  [[nodiscard]] const DevicesV3Config& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<DeviceElement3D>& elements() const noexcept { return elems_; }
  [[nodiscard]] const DevicesV3Summary& lastSummary() const noexcept { return summary_; }

 private:
  void evaluate();

  DevicesV3Config cfg_;
  double time_s_ = 0.0;
  std::vector<DeviceElement3D> elems_;
  DevicesV3Summary summary_{};
};

}  // namespace ms
