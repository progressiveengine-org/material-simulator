// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <array>
#include <cstdint>
#include <string_view>
#include <vector>

namespace ms {

enum class CrtV2DeviceMode : std::uint8_t {
  CrtTvFullRaster = 0,       // Working CRT TV 2.0: 32x24 P22 RGB screen, shadow-mask doming, 3D magnet & degauss!
  BldcMotorElectromag = 1,   // 3-phase BLDC motor: Maxwell torque, Steinmetz core iron loss & copper I^2R heat
  SuperconductorMeissner = 2,// YBCO high-Tc (92 K) superconductor Meissner / flux-pinning levitation vs T
};

struct CrtPhosphorPixel {
  int ix = 0, iy = 0;
  double r = 0.0, g = 0.0, b = 0.0;  // Live P22 RGB phosphor luminance with misconvergence & persistence
};

struct CrtV2DeviceConfig {
  CrtV2DeviceMode mode = CrtV2DeviceMode::CrtTvFullRaster;
  // CRT TV 2.0 parameters
  double anode_kv = 25.0;          // EHT accelerating voltage [kV]
  double magnet_x_norm = 0.25;     // External Neodymium magnet X position [-1..+1]
  double magnet_moment_am2 = 0.0;  // External magnet dipole moment [A*m^2] (0 = pure image, >0 = color distortion!)
  int test_pattern = 0;            // 0 = SMPTE Color Bars, 1 = Checkerboard, 2 = Crosshatch
  // BLDC Motor parameters
  double stator_current_a = 42.0;  // RMS phase current [A]
  double motor_rpm = 3600.0;       // Rotor speed [RPM]
  // Superconductor Meissner parameters
  double cryo_temp_k = 77.0;       // Liquid N2 = 77 K, YBCO T_c = 92 K
  double track_field_t = 0.55;     // Halbach track surface magnetic field [T]
};

struct CrtV2DeviceSummary {
  double sim_time_s = 0.0;
  // CRT TV 2.0
  double beam_beta = 0.30;
  double mask_temp_c = 45.0;
  double mask_doming_um = 12.0;
  double rgb_misconvergence_mm = 0.0;
  double residual_magnetization = 0.0;
  bool degaussing_active = false;
  // BLDC Motor
  double em_torque_nm = 0.0;
  double mech_power_kw = 0.0;
  double efficiency_pct = 92.0;
  double winding_temp_c = 75.0;
  // Superconductor Meissner
  double levitation_gap_mm = 0.0;
  double superconducting_frac = 1.0;
  bool meissner_active = true;
};

[[nodiscard]] CrtV2DeviceMode parseCrtV2DeviceMode(std::string_view name) noexcept;

/// Working CRT Television 2.0 & First-Principles Physical Devices Lab:
///   - Live 32x24 P22 RGB phosphor raster, SMPTE test patterns, shadow-mask doming, interactive
///     Neodymium magnet purity distortion, and decaying 60 Hz AC Degauss Coil.
///   - 3-Phase BLDC Motor Maxwell electromagnetic torque, Steinmetz iron loss & copper thermal model.
///   - YBCO High-Tc Superconductor (T_c = 92 K) Meissner levitation height vs cryogenic temperature.
class CrtV2DevicesSolver {
 public:
  explicit CrtV2DevicesSolver(const CrtV2DeviceConfig& cfg = {});

  void configure(const CrtV2DeviceConfig& cfg);
  void triggerDegauss();
  [[nodiscard]] CrtV2DeviceSummary step(double dt_s);

  [[nodiscard]] const CrtV2DeviceConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<CrtPhosphorPixel>& screen() const noexcept { return screen_; }
  [[nodiscard]] int screenW() const noexcept { return sw_; }
  [[nodiscard]] int screenH() const noexcept { return sh_; }
  [[nodiscard]] double rotorAngleRad() const noexcept { return rotor_angle_; }
  [[nodiscard]] const CrtV2DeviceSummary& lastSummary() const noexcept { return summary_; }

 private:
  void updateCrtRaster(double dt_s);
  void evaluateBldc(double dt_s);
  void evaluateSuperconductor();

  CrtV2DeviceConfig cfg_;
  double time_s_ = 0.0;
  double rotor_angle_ = 0.0;
  double degauss_timer_s_ = 0.0;
  double residual_mag_ = 0.0;
  int sw_ = 16;
  int sh_ = 12;
  std::vector<CrtPhosphorPixel> screen_;
  CrtV2DeviceSummary summary_{};
};

}  // namespace ms
