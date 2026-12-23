// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstddef>
#include <cstdint>
#include <string_view>
#include <vector>

#include "core/invariants.h"
#include "materials/constitutive_models.h"
#include "materials/material_spec.h"

namespace ms {

/// Multi-axis CNC / Fiber Laser toolpath contours carved into a 3D metal billet.
enum class CncToolpathPreset : std::uint8_t {
  PocketSpiral = 0,      // Aerospace rib rectangular spiral pocket milling
  GearBlankContour = 1,  // Involute gear hub & tooth-slot circular contour
  LaserStarCutout = 2,   // Focused 2 kW fiber laser thermal kerf cutout (HAZ + melt glow)
  Tilted5AxisBevel = 3,  // 5-axis tilted swarf bevel contour (dynamic A/B tool tilt)
};

struct CncSparkParticle {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double temperature_k = 1000.0;
  double life = 1.0;
  bool is_spark = false;
};

struct CncContour3DConfig {
  double billet_size_x_m = 0.12;      // 120 mm x 120 mm x 26 mm metal workpiece
  double billet_size_z_m = 0.12;
  double billet_height_m = 0.026;
  int grid_n = 36;                    // 36x36 heightfield & thermal HAZ grid
  double tool_radius_m = 0.006;       // 12 mm diameter phantom 4-flute end-mill (or laser kerf)
  double depth_of_cut_m = 0.006;      // Axial cut depth a_p [m]
  double cutting_speed_m_s = 2.4;     // Peripheral cutting speed v_c [m/s]
  double feed_rate_m_s = 0.028;       // Contour feed progression speed [m/s]
  CncToolpathPreset preset = CncToolpathPreset::PocketSpiral;
  SimulationMode mode = SimulationMode::RealTime;
};

struct CncContour3DSummary {
  double progress_pct = 0.0;
  double tool_x_m = 0.0;
  double tool_y_m = 0.0;
  double tool_z_m = 0.0;
  double tool_tilt_x_rad = 0.0;       // 5-axis dynamic tilt around X [rad]
  double tool_tilt_z_rad = 0.0;       // 5-axis dynamic tilt around Z [rad]
  double spindle_angle_rad = 0.0;
  double removed_volume_cm3 = 0.0;
  double cutting_force_n = 0.0;
  double peak_haz_temp_k = PhysicalInvariants::kDefaultAmbientK;
  double chatter_index = 0.0;         // >= 1.0 indicates regenerative chatter ripples
  std::size_t active_sparks = 0;
  bool laser_mode = false;
};

/// 5-Axis Contour CNC & Fiber Laser 3D Metal Workpiece Carving Solver.
/// Physically removes material along multi-axis contours (zero CNC machine frame modeled),
/// solves 2D surface Fourier HAZ diffusion, predicts chatter ripples, and ejects glowing chips/sparks.
class CncContour3DSolver {
 public:
  CncContour3DSolver(
      const MaterialSpec& mat,
      const JohnsonCookParams& jc,
      const CncContour3DConfig& cfg = {});

  void reset();
  void configure(const MaterialSpec& mat, const JohnsonCookParams& jc, const CncContour3DConfig& cfg);

  /// Advances the 5-axis phantom cutter / laser along the programmed toolpath by `dt_s` [s].
  CncContour3DSummary step(double dt_s);

  /// Packs grid height & normalized HAZ temperature into `[h_norm, temp_norm]` (2 floats/cell)
  /// for zero-copy WebAssembly 2D heightfield / thermal canvas rendering.
  [[nodiscard]] std::size_t packHeightfieldForRender(float* out_buf, std::size_t max_cells) const noexcept;

  [[nodiscard]] const CncContour3DConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<double>& heightsM() const noexcept { return heights_m_; }
  [[nodiscard]] const std::vector<double>& tempsK() const noexcept { return temps_k_; }
  [[nodiscard]] const std::vector<CncSparkParticle>& sparks() const noexcept { return sparks_; }
  [[nodiscard]] const CncContour3DSummary& lastSummary() const noexcept { return last_summary_; }

 private:
  void sampleToolpath(double u, double& ox, double& oz, double& tilt_x, double& tilt_z) const noexcept;

  MaterialSpec mat_;
  JohnsonCookParams jc_;
  CncContour3DConfig cfg_;

  double path_u_ = 0.0;
  double spindle_angle_ = 0.0;
  double removed_vol_m3_ = 0.0;
  std::uint32_t rng_state_ = 0x51a7b3u;
  CncContour3DSummary last_summary_{};

  std::vector<double> heights_m_;
  std::vector<double> temps_k_;
  std::vector<double> temps_next_;
  std::vector<CncSparkParticle> sparks_;
};

[[nodiscard]] CncToolpathPreset parseCncToolpathPreset(std::string_view preset_id) noexcept;

}  // namespace ms
