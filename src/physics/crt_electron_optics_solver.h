// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstddef>
#include <vector>

namespace ms {

/// Working Cathode-Ray Tube (CRT) Television physics specification (SI, CODATA 2022).
struct CrtTubeSpec {
  // Electron gun & thermionic cathode (BaO/SrO oxide-coated cathode on heated filament)
  double cathode_temp_k = 1100.0;         // Operating oxide cathode temperature [K] (~827 C)
  double work_function_ev = 1.65;         // Oxide cathode effective work function [eV]
  double richardson_a_a_m2k2 = 1.0e4;     // Effective Richardson constant A_G [A/(m^2*K^2)]
  double emitting_area_m2 = 1.5e-6;       // Cathode active spot area [m^2]
  double wehnelt_grid_v = 45.0;           // Effective extracting control-grid voltage [V]
  double cathode_grid_gap_m = 0.0005;     // Cathode-to-G1 spacing [m]

  // Final ultor anode accelerating voltage (typical color CRT: 25 kV)
  double anode_voltage_v = 25000.0;       // High voltage [V]

  // Magnetic deflection yoke & tube geometry
  double yoke_start_z_m = 0.08;           // Axial start of magnetic deflection field [m]
  double yoke_length_m = 0.06;            // Axial length of deflection yoke [m]
  double screen_z_m = 0.36;               // Distance from cathode/gun to phosphor screen [m]
  double screen_half_width_m = 0.24;      // 4:3 CRT faceplate half-width [m]
  double screen_half_height_m = 0.18;     // 4:3 CRT faceplate half-height [m]

  // Glass vacuum envelope (faceplate under 1 atm external pressure)
  double faceplate_thickness_m = 0.014;   // Lead-barium CRT glass thickness [m]

  // P22 RGB phosphor luminous efficacy (~18-35 lm/W at 25 kV)
  double phosphor_efficacy_lm_w = 24.0;
};

struct CrtTrajectoryPoint {
  double x_m = 0.0;
  double y_m = 0.0;
  double z_m = 0.0;
};

struct CrtBeamResult {
  double richardson_current_a = 0.0;       // Thermionic emission saturation current [A]
  double space_charge_limit_a = 0.0;       // Child-Langmuir space-charge limited current [A]
  double actual_beam_current_a = 0.0;      // min(Richardson, Child-Langmuir) [A]
  double relativistic_beta = 0.0;          // v / c [-]
  double lorentz_gamma = 1.0;              // 1 / sqrt(1 - beta^2) [-]
  double electron_speed_m_s = 0.0;         // Relativistic beam speed [m/s]
  double landing_x_m = 0.0;                // Horizontal hit position on phosphor screen [m]
  double landing_y_m = 0.0;                // Vertical hit position on phosphor screen [m]
  double beam_power_w = 0.0;               // Deposited anode beam power [W]
  double phosphor_luminous_flux_lm = 0.0;  // Emitted visible light flux [lm]
  double vacuum_faceplate_stress_mpa = 0.0;// Peak atmospheric bending stress in glass [MPa]
  bool hit_phosphor_screen = false;
  std::vector<CrtTrajectoryPoint> trajectory;
};

/// External magnetic dipole (e.g., handheld neodymium magnet near the CRT glass faceplate)
/// producing a 3D Biot-Savart dipole field B_dip(r) that distorts beam raster & RGB color purity.
struct CrtExternalMagnet {
  bool enabled = false;
  double x_m = 0.0;           // Lateral magnet position on screen plane [m]
  double y_m = 0.0;           // Vertical magnet position on screen plane [m]
  double z_m = 0.375;         // Axial distance just in front of phosphor screen [m]
  double moment_z_am2 = 8.0;  // Magnetic dipole moment along +Z [A*m^2] (~N52 bar magnet)
};

/// RGB tri-gun color CRT simulation output (Red, Green, Blue electron guns + purity error).
struct CrtColorTriadResult {
  CrtBeamResult red;
  CrtBeamResult green;
  CrtBeamResult blue;
  double color_misconvergence_mm = 0.0;  // Max R-G-B landing separation at screen [mm]
  double purity_distortion_idx = 0.0;    // Normalized rainbow purity error [0 = pure, >= 1 = severe]
};

/// Simulates a single electron beamlet from thermionic emission through relativistic
/// acceleration and 3D Boris-pushed magnetic deflection `(bx_t, by_t)` [Tesla] onto
/// the P22 phosphor screen (`bx_t` deflects vertically in Y; `by_t` deflects horizontally in X).
[[nodiscard]] CrtBeamResult simulateCrtElectronBeam(
    const CrtTubeSpec& tube,
    double yoke_bx_tesla,
    double yoke_by_tesla,
    int n_steps = 120) noexcept;

/// Simulates a single beamlet launched from `(gun_x_m, gun_y_m)` with convergence aim `(aim_vx_ratio, aim_vy_ratio)`
/// under combined deflection yoke AND an external 3D neodymium dipole magnet.
[[nodiscard]] CrtBeamResult simulateCrtElectronBeamWithMagnet(
    const CrtTubeSpec& tube,
    double yoke_bx_tesla,
    double yoke_by_tesla,
    const CrtExternalMagnet& magnet,
    double gun_x_m = 0.0,
    double gun_y_m = 0.0,
    int n_steps = 120) noexcept;

/// Simulates all three in-line color CRT guns (Red, Green, Blue) converged onto the same
/// shadow-mask triad aperture, quantifying real Lorentz misconvergence under an external magnet.
[[nodiscard]] CrtColorTriadResult simulateColorCrtTriad(
    const CrtTubeSpec& tube,
    double yoke_bx_tesla,
    double yoke_by_tesla,
    const CrtExternalMagnet& magnet,
    int n_steps = 96) noexcept;

}  // namespace ms
