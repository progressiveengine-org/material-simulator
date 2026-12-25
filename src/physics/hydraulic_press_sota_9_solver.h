// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include "physics/glass_fracture_3d_solver.h"
#include "physics/metal_tube_shell_3d_solver.h"

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

/// Real-world specimen materials for the SOTA 9.0 500-Ton Industrial Hydraulic Press Lab.
enum class PressSpecimenKind : std::uint8_t {
  TemperedGlassCubeEsg = 0,   // 100mm ESG glass cube -> supersonic Voronoi optical shatter (Optical Glass 2.0)
  ConcreteCylinderC30 = 1,    // EN 12390-3 / ASTM C39 C30/37 cylinder -> 62.5 deg Mohr-Coulomb hourglass shear cone
  AluminumTubeAl6061 = 2,     // D=90mm t=2.5mm Al-6061-T6 tube -> Alexander (1960) progressive concertina folding
  SteelTubeS235 = 3,          // D=90mm t=3.0mm S235JR steel tube -> high-load plastic buckle folds & hinge heating
  BearingSteelBall52100 = 4,  // D=70mm AISI 52100 62 HRC ball -> Hertzian contact + explosive Brazilian cleavage
  RubberCylinderShore70 = 5,  // D=100mm Shore 70A elastomer -> Mooney-Rivlin incompressible (J=1) barreling + 100% spring-back
  PaperStackReam500 = 6,      // 500-sheet cellulose paper stack -> exponential compaction + explosive equatorial delamination
};

struct HydraulicPressSota9Config {
  PressSpecimenKind specimen = PressSpecimenKind::TemperedGlassCubeEsg;
  double max_tonnage_t = 300.0;      // [10 .. 500 metric tons] hydraulic relief valve limit (98.1 .. 4905 kN)
  double platen_speed_mms = 12.0;    // [0.5 .. 50.0 mm/s] ram speed (drives Johnson-Cook strain-rate sensitivity)
  bool cycle_retract = true;         // Retract ram after peak stroke / load arrest to observe elastic spring-back vs permanent set
  int substeps = 4;                  // 4 (real-time 60 FPS) .. 32 (high-precision exact convergence mode)
};

struct PressSota9Fragment3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double wx = 0.0, wy = 0.0, wz = 0.0;
  double sx = 0.02, sy = 0.02, sz = 0.02;
  std::uint32_t color_hex = 0x9ca3afu;
  bool active = false;
  bool is_spark = false;
};

struct PressCurveSample {
  double disp_mm = 0.0;
  double force_kn = 0.0;
  double stress_mpa = 0.0;
  double strain_01 = 0.0;
};

struct PressVoronoiGlassShard {
  double cx = 0.0, cy = 0.0, cz = 0.0;
  double px = 0.0, py = 0.0, pz = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double wx = 0.0, wy = 0.0, wz = 0.0;
  double half_x = 0.015, half_y = 0.015, half_z = 0.015;
  bool detached = false;
};

struct HydraulicPressSota9Summary {
  double sim_time_s = 0.0;
  double specimen_h0_m = 0.16;
  double specimen_d0_m = 0.10;
  double current_height_m = 0.16;
  double platen_y_m = 0.18;
  double displacement_mm = 0.0;
  double axial_strain_01 = 0.0;
  double permanent_strain_01 = 0.0;
  double radial_bulge_ratio = 1.0;   // r_max / r_0 (exact 1/sqrt(lambda) for incompressible rubber!)
  double volume_jacobian_j = 1.0;    // det(F) = lambda_z * lambda_r^2
  double force_kn = 0.0;
  double peak_force_kn = 0.0;
  double mean_crush_force_kn = 0.0;
  double analytical_ref_kn = 0.0;
  double eng_stress_mpa = 0.0;
  double true_stress_mpa = 0.0;
  double peak_stress_mpa = 0.0;
  double hertz_contact_radius_mm = 0.0;
  double hertz_peak_pressure_gpa = 0.0;
  double stored_elastic_j = 0.0;
  double absorbed_work_j = 0.0;
  double shear_cone_angle_deg = 62.5;
  double damage_01 = 0.0;
  double temp_rise_k = 0.0;
  int active_fragments = 0;
  int active_glass_shards = 0;
  int active_sparks = 0;
  int concertina_lobes = 0;
  bool fractured = false;
  bool stalled_at_tonnage_limit = false;
  bool retracting = false;
  std::string phase = "APPROACHING";
  std::string failure_mode = "INTACT";
};

[[nodiscard]] PressSpecimenKind parsePressSpecimenKind(std::string_view name) noexcept;

/// SOTA 9.0 500-Ton Industrial Hydraulic Press & Multi-Material Progressive Fracture Solver.
/// Unifies 7 distinct continuum constitutive regimes under one real-time & high-precision kernel:
/// tempered ESG glass Poisson explosive Voronoi shatter, C30/37 Mohr-Coulomb hourglass shear cone,
/// Alexander (1960) progressive metallic concertina folding + Johnson-Cook strain-rate hardening,
/// Hertzian/Brazilian hardened bearing ball cleavage, Mooney-Rivlin incompressible rubber (J=1)
/// with 100% elastic spring-back, and Gibson-Ashby/Kawabata cellulose paper stack explosive delamination.
class HydraulicPressSota9Solver {
 public:
  explicit HydraulicPressSota9Solver(const HydraulicPressSota9Config& cfg = {});

  void reset();
  void setConfig(const HydraulicPressSota9Config& cfg);
  [[nodiscard]] HydraulicPressSota9Summary step(double dt_s);

  [[nodiscard]] TubeShellMeshData buildDeformedSpecimenMesh() const;
  [[nodiscard]] FracturedGlassMeshData buildOpticalGlassShatterMesh() const;
  [[nodiscard]] std::string statusJson() const;

  // Analytical reference solutions for Experimental V&V 8.0 (VV-186 .. VV-200)
  [[nodiscard]] static double analyticalMohrCoulombShearAngleDeg(double friction_angle_deg) noexcept;
  [[nodiscard]] static double analyticalBrazilianTensileMpa(double force_n, double diameter_m, double length_m) noexcept;
  [[nodiscard]] static double analyticalAlexanderMeanCrushKn(double sy_mpa, double d_mm, double t_mm) noexcept;
  [[nodiscard]] static double analyticalMooneyRivlinCompressiveMpa(double lambda, double c10_mpa, double c01_mpa) noexcept;
  [[nodiscard]] static double analyticalHertzContactRadiusMm(double force_n, double radius_m, double e_star_gpa) noexcept;
  [[nodiscard]] static double analyticalHertzPeakPressureGpa(double force_n, double contact_radius_m) noexcept;
  [[nodiscard]] static double analyticalJohnsonCookRateFactor(double strain_rate_s, double ref_rate_s, double c_jc) noexcept;

  [[nodiscard]] const HydraulicPressSota9Config& config() const noexcept { return cfg_; }
  [[nodiscard]] const HydraulicPressSota9Summary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::vector<PressSota9Fragment3D>& fragments() const noexcept { return fragments_; }
  [[nodiscard]] const std::vector<PressCurveSample>& forceCurve() const noexcept { return curve_; }

 private:
  void initSpecimenGeometry();
  void triggerExplosiveFracture(double current_stress_mpa);
  void stepSubstep(double dt);

  HydraulicPressSota9Config cfg_{};
  HydraulicPressSota9Summary summary_{};
  std::vector<PressSota9Fragment3D> fragments_;
  std::vector<PressVoronoiGlassShard> glass_shards_;
  std::vector<GlassSpallParticle3D> glass_spall_;
  std::vector<PressCurveSample> curve_;

  double time_s_ = 0.0;
  double platen_y_ = 0.20;
  double spec_h0_ = 0.16;
  double spec_d0_ = 0.10;
  double spec_t_mm_ = 2.5;
  double spec_h_ = 0.16;
  double perm_strain_ = 0.0;
  double max_strain_reached_ = 0.0;
  double crush_force_accum_ = 0.0;
  int crush_force_samples_ = 0;
  double hold_timer_s_ = 0.0;
  double curve_sample_accum_ = 0.0;
  bool fractured_ = false;
  bool retracting_ = false;
  bool stalled_ = false;
};

}  // namespace ms
