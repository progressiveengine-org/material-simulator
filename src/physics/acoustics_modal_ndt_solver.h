// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "materials/material_spec.h"

namespace ms {

enum class AcousticsNdtMode : std::uint8_t {
  ModalMaterialAudio = 0,    // 8-mode physical FEM eigenfrequencies + Q-factor damping for WebAudio synthesis
  UltrasonicPulseEchoNdt = 1,// 2.5 MHz 3D compressional wave pulse-echo weld/casting flaw detector (A-scan)
};

struct AcousticModalMode {
  int mode_index = 1;
  double freq_hz = 440.0;
  double damping_zeta = 0.002;
  double amplitude = 1.0;
};

struct AcousticsNdtConfig {
  AcousticsNdtMode mode = AcousticsNdtMode::UltrasonicPulseEchoNdt;
  double specimen_length_m = 0.28;
  double specimen_thick_m = 0.045;
  double flaw_depth_mm = 19.5;     // Hidden internal crack/porosity depth below top surface [mm]
  double flaw_size_mm = 6.5;       // Internal flaw reflector diameter [mm]
  double probe_freq_mhz = 2.5;     // Ultrasonic transducer frequency [MHz]
};

struct AcousticsNdtSummary {
  double longitudinal_c_m_s = 5900.0;
  double shear_c_m_s = 3200.0;
  double fundamental_hz = 440.0;
  double quality_factor_q = 400.0;
  double detected_flaw_depth_mm = 0.0;
  double backwall_echo_us = 0.0;
  double flaw_echo_us = 0.0;
  double flaw_snr_db = 0.0;
  bool flaw_detected = false;
};

[[nodiscard]] AcousticsNdtMode parseAcousticsNdtMode(std::string_view name) noexcept;

/// Modal Vibroacoustics & 3D Ultrasonic Nondestructive Testing (NDT) Solver:
///   - Computes exact analytical/FEM beam & plate flexural/longitudinal modal spectrum (f_1..f_8, zeta_k)
///     for real-time procedural WebAudio material shatter/ring synthesis.
///   - Simulates 1D/3D FDTD ultrasonic compressional wave pulse-echo reflection off hidden weld/cast flaws.
class AcousticsModalNdtSolver {
 public:
  explicit AcousticsModalNdtSolver(const MaterialSpec& mat, const AcousticsNdtConfig& cfg = {});

  void configure(const MaterialSpec& mat, const AcousticsNdtConfig& cfg);
  [[nodiscard]] AcousticsNdtSummary evaluate();

  [[nodiscard]] std::string modalSpectrumJson() const;

  [[nodiscard]] const AcousticsNdtConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const MaterialSpec& material() const noexcept { return mat_; }
  [[nodiscard]] const std::vector<AcousticModalMode>& modes() const noexcept { return modes_; }
  [[nodiscard]] const std::vector<double>& aScanWaveform() const noexcept { return ascan_; }
  [[nodiscard]] const AcousticsNdtSummary& lastSummary() const noexcept { return summary_; }

 private:
  MaterialSpec mat_;
  AcousticsNdtConfig cfg_;
  std::vector<AcousticModalMode> modes_;
  std::vector<double> ascan_;  // 96-sample pulse-echo A-scan amplitude envelope
  AcousticsNdtSummary summary_{};
};

}  // namespace ms
