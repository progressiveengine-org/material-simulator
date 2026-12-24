// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string_view>
#include <vector>

#include "core/invariants.h"

namespace ms {

enum class BlastFsiPreset : std::uint8_t {
  UrbanBuildingBlast = 0,   // TNT/C4 standoff blast hitting multi-panel fracturing building facade (2-way FSI)
  MachStemGroundBurst = 1,  // Elevated height-of-burst producing Mach Stem ground reflection & blast shield loading
  SodShockTube1D = 2,       // Classic 1D Sod shock tube Riemann verification benchmark
};

/// Deformable & fracturing structural wall panel coupled two-way with the Euler gas grid.
/// Integrates incident/reflected blast overpressure on fluid-solid faces; when damage reaches 1.0,
/// its solid cells dynamically breach open into gas cells so the shock rushes inside!
struct BlastFsiPanel {
  int id = 0;
  int ix0 = 0, ix1 = 0;  // Grid cell index bounds [ix0, ix1)
  int iy0 = 0, iy1 = 0;  // Grid cell index bounds [iy0, iy1)
  double thickness_m = 0.22;
  double mass_per_area_kg_m2 = 420.0;
  double yield_pressure_pa = 120.0e3;    // Flexural yield overpressure threshold
  double rupture_disp_m = 0.085;         // Ultimate breach displacement [m]
  double displacement_m = 0.0;
  double velocity_m_s = 0.0;
  double peak_pressure_pa = 0.0;
  double impulse_pa_s = 0.0;
  double damage = 0.0;                   // [0 = intact, 1 = breached]
  bool breached = false;
};

struct BlastFsiConfig {
  BlastFsiPreset preset = BlastFsiPreset::UrbanBuildingBlast;
  int nx = 72;
  int ny = 44;
  double domain_lx_m = 14.0;
  double domain_ly_m = 8.5;
  double charge_mass_tnt_kg = 45.0;      // Equivalent TNT mass [kg]
  double burst_x_m = 3.2;                // Detonation center X [m]
  double burst_y_m = 1.8;                // Height-of-burst Y [m]
  double wall_strength_scale = 1.0;      // Multiplier on panel yield pressure (0.3 = masonry, 2.5 = bunker)
  double gamma = 1.4;                    // Ideal-gas ratio of specific heats for shocked air
  SimulationMode mode = SimulationMode::RealTime;
};

struct BlastFsiSummary {
  double time_ms = 0.0;
  double peak_overpressure_kpa = 0.0;    // Current max (p - p_atm) across domain [kPa]
  double max_reflected_kpa = 0.0;        // Historical peak overpressure on any FSI panel [kPa]
  double max_mach_number = 0.0;
  double peak_impulse_kpa_ms = 0.0;
  double max_panel_disp_mm = 0.0;
  std::size_t breached_panels = 0;
  std::size_t total_panels = 0;
  int steps_executed = 0;
};

/// 2D Finite-Volume Compressible Blast Gas Dynamics Solver (MUSCL-Minmod + HLLC Riemann)
/// with JWL-calibrated detonation fireball initialization, reflective ground (Mach Stem),
/// shock diffraction around obstacles, and true Two-Way Fluid-Structure Interaction (FSI) panel blowout.
class BlastEulerFsiSolver {
 public:
  explicit BlastEulerFsiSolver(const BlastFsiConfig& cfg = {});

  void configure(const BlastFsiConfig& cfg);
  void reset();
  BlastFsiSummary step(double dt_s);

  /// Packs cell-center `[overpressure_kpa, speed_m_s, solid_or_breach_flag]` (3 floats/cell)
  /// for fast WebAssembly canvas & 3D Progressive Engine rendering.
  [[nodiscard]] std::size_t packFieldForRender(float* out_buf, std::size_t max_cells) const noexcept;

  [[nodiscard]] const BlastFsiConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] int nx() const noexcept { return cfg_.nx; }
  [[nodiscard]] int ny() const noexcept { return cfg_.ny; }
  [[nodiscard]] double dx() const noexcept { return dx_; }
  [[nodiscard]] double dy() const noexcept { return dy_; }
  [[nodiscard]] double timeS() const noexcept { return time_s_; }
  [[nodiscard]] double cellPressurePa(int ix, int iy) const noexcept;
  [[nodiscard]] double cellDensity(int ix, int iy) const noexcept;
  [[nodiscard]] double cellVelocityX(int ix, int iy) const noexcept;
  [[nodiscard]] double cellVelocityY(int ix, int iy) const noexcept;
  [[nodiscard]] bool isSolidCell(int ix, int iy) const noexcept;
  [[nodiscard]] const std::vector<BlastFsiPanel>& panels() const noexcept { return panels_; }
  [[nodiscard]] const BlastFsiSummary& lastSummary() const noexcept { return last_summary_; }

 private:
  struct ConsVar {
    double rho = 1.225;
    double rhou = 0.0;
    double rhov = 0.0;
    double E = 253312.5;
  };

  struct PrimVar {
    double rho = 1.225;
    double u = 0.0;
    double v = 0.0;
    double p = 101325.0;
  };

  [[nodiscard]] PrimVar consToPrim(const ConsVar& c) const noexcept;
  [[nodiscard]] ConsVar primToCons(const PrimVar& p) const noexcept;
  [[nodiscard]] std::array<double, 4> hllcFluxX(const PrimVar& L, const PrimVar& R) const noexcept;
  [[nodiscard]] std::array<double, 4> hllcFluxY(const PrimVar& B, const PrimVar& T) const noexcept;
  [[nodiscard]] double computeStableDt() const noexcept;
  void stepSingle(double dt);
  void updateFsiPanels(double dt);
  [[nodiscard]] BlastFsiSummary summarize(int steps) const noexcept;

  BlastFsiConfig cfg_;
  double dx_ = 0.2;
  double dy_ = 0.2;
  double time_s_ = 0.0;
  double max_reflected_pa_ = 0.0;

  std::vector<ConsVar> cells_;
  std::vector<ConsVar> next_cells_;
  std::vector<std::uint8_t> solid_;      // 0 = fluid gas, 1 = active solid wall, 2 = rigid immovable floor/roof
  std::vector<int> cell_panel_id_;       // -1 or index into panels_
  std::vector<BlastFsiPanel> panels_;
  BlastFsiSummary last_summary_{};
};

[[nodiscard]] BlastFsiPreset parseBlastFsiPreset(std::string_view preset_id) noexcept;

}  // namespace ms
