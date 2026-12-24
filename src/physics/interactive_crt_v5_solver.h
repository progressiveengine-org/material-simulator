// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class CrtTestPattern : std::uint8_t {
  SmpteColorBars = 0,
  CrosshatchGrid = 1,
  OscilloscopeLissajous = 2,
  ThermalSpectrum = 3,
};

struct CrtV5Config {
  CrtTestPattern pattern = CrtTestPattern::SmpteColorBars;
  double anode_kv = 25.0;          // 10..35 kV relativistic acceleration voltage
  double magnet_x = 0.0;           // -0.22..0.22 m across phosphor face
  double magnet_y = 0.0;           // -0.16..0.16 m
  double magnet_strength_mt = 0.0; // 0..450 mT Neodymium N52 magnet!
};

struct CrtBeamRay3D {
  std::vector<std::array<double, 3>> points;
  int gun = 0;  // 0=Red, 1=Green, 2=Blue
};

struct CrtPhosphorCell3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double r = 0.0, g = 0.0, b = 0.0;
  double purity_shift_mm = 0.0;
};

struct CrtGlassShard3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double size_m = 0.025;
};

struct CrtV5Summary {
  double sim_time_s = 0.0;
  double beta_vc = 0.30;
  double gamma_rel = 1.049;
  double larmor_radius_mm = 0.0;
  double beam_deflection_mm = 0.0;
  double color_purity_error_pct = 0.0;
  double degauss_field_mt = 0.0;
  double residual_magnetization_mt = 0.0;
  double vacuum_pa = 1.0e-5;
  int shard_count = 0;
  bool imploded = false;
  std::string status = "CRT NOMINAL (25 kV)";
};

[[nodiscard]] CrtTestPattern parseCrtTestPattern(std::string_view name) noexcept;

/// Working Interactive 3D CRT TV 5.0 with Draggable Neodymium Magnet, 60 Hz Degauss & Vacuum Implosion.
class InteractiveCrtV5Solver {
 public:
  explicit InteractiveCrtV5Solver(const CrtV5Config& cfg = {});

  void configure(const CrtV5Config& cfg);
  void setMagnet(double x_m, double y_m, double strength_mt) noexcept;
  void triggerDegauss() noexcept;
  void triggerVacuumImplosion();
  void reset();
  [[nodiscard]] CrtV5Summary step(double dt_s);

  /// Exact relativistic electron Larmor gyroradius r_L = gamma * m_e * v / (e * B) [mm].
  [[nodiscard]] static double analyticalLorentzRadiusMm(double anode_kv, double b_field_mt) noexcept;

  [[nodiscard]] const CrtV5Config& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<CrtBeamRay3D>& beams() const noexcept { return beams_; }
  [[nodiscard]] const std::vector<CrtPhosphorCell3D>& phosphorGrid() const noexcept { return phosphor_; }
  [[nodiscard]] const std::vector<CrtGlassShard3D>& shards() const noexcept { return shards_; }
  [[nodiscard]] const CrtV5Summary& lastSummary() const noexcept { return summary_; }
  [[nodiscard]] std::string statusJson() const;

 private:
  void updatePhosphorAndBeams();

  CrtV5Config cfg_;
  double time_s_ = 0.0;
  double degauss_timer_s_ = 0.0;
  double residual_mag_mt_ = 0.0;
  double implosion_t_s_ = 0.0;
  bool imploded_ = false;
  std::vector<CrtBeamRay3D> beams_;
  std::vector<CrtPhosphorCell3D> phosphor_;
  std::vector<CrtGlassShard3D> shards_;
  CrtV5Summary summary_{};
};

}  // namespace ms
