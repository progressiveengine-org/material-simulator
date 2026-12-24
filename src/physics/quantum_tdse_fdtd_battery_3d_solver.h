// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <complex>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class QuantumEmBatteryMode : std::uint8_t {
  TdseQuantumTunneling = 0,     // Real Split-Step Radix-2 FFT 1D/2D Schrodinger wavepacket barrier tunneling
  TdseDoubleSlitOrbital = 1,    // Double-slit Young interference fringes + 3D Hydrogen 2pz/3dz2 orbital density
  MaxwellFdtdStealthRcs = 2,    // Yee FDTD stealth facet vs flat plate RCS (dBsm) + 8-element phased array
  LiIon18650RunawayCascade = 3, // 4-stage Arrhenius exothermic thermal runaway across 4x4 18650 battery module
};

struct QuantumEmBatteryConfig {
  QuantumEmBatteryMode mode = QuantumEmBatteryMode::TdseQuantumTunneling;
  double primary_param = 2.5;   // Barrier V0 [eV] / Slit sep [nm] / Freq [GHz] / Nail abuse energy [kJ]
  double secondary_param = 0.8; // Barrier width [nm] / Wave E0 [eV] / Stealth angle [deg] / Ambient [C]
  bool shield_or_barrier = true;// Enable stealth RAM/facets OR aerogel thermal barrier between 18650 cells
};

struct BatteryCell18650 {
  int row = 0, col = 0;
  double temp_c = 25.0;
  double sei_frac = 1.0;
  double cathode_frac = 1.0;
  bool venting = false;
  bool runaway = false;
};

struct QuantumEmBatterySummary {
  double sim_time_s = 0.0;
  double tdse_norm_l2 = 1.0;
  double tdse_transmission_prob = 0.0;
  double tdse_reflection_prob = 0.0;
  double young_fringe_spacing_nm = 0.0;
  double stealth_rcs_dbsm = 0.0;
  double flat_plate_rcs_dbsm = 0.0;
  double array_gain_dbi = 0.0;
  double battery_peak_temp_c = 25.0;
  int battery_runaway_cells = 0;
  std::string status = "CONVERGED";
};

[[nodiscard]] QuantumEmBatteryMode parseQuantumEmBatteryMode(std::string_view name) noexcept;

/// Real Split-Step FFT TDSE Quantum Solver + 3D Maxwell FDTD Stealth RCS / Phased Array +
/// 4x4 Li-Ion 18650 Nail-Penetration Thermal Runaway Module Cascade.
class QuantumTdseFdtdBattery3DSolver {
 public:
  explicit QuantumTdseFdtdBattery3DSolver(const QuantumEmBatteryConfig& cfg = {});

  void reset();
  [[nodiscard]] QuantumEmBatterySummary step(double dt_s);
  [[nodiscard]] std::string statusJson() const;

  [[nodiscard]] const QuantumEmBatteryConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<double>& probDensity() const noexcept { return prob_density_; }
  [[nodiscard]] const std::vector<double>& potentialEv() const noexcept { return potential_ev_; }
  [[nodiscard]] const std::vector<double>& emFieldEz() const noexcept { return em_ez_; }
  [[nodiscard]] const std::vector<BatteryCell18650>& batteryCells() const noexcept { return cells_; }
  [[nodiscard]] const QuantumEmBatterySummary& summary() const noexcept { return summary_; }

  [[nodiscard]] static double analyticalFlatPlateRcsDbsm(double area_m2, double freq_ghz) noexcept;
  [[nodiscard]] static double analyticalDoubleSlitFringeNm(double wavelength_nm, double screen_l_nm, double slit_d_nm) noexcept;

 private:
  static void fft1d(std::vector<std::complex<double>>& a, bool inverse);

  QuantumEmBatteryConfig cfg_{};
  std::vector<std::complex<double>> psi_;
  std::vector<double> prob_density_;
  std::vector<double> potential_ev_;
  std::vector<double> em_ez_;
  std::vector<double> em_hy_;
  std::vector<BatteryCell18650> cells_;
  double time_s_ = 0.0;
  QuantumEmBatterySummary summary_{};
};

}  // namespace ms
