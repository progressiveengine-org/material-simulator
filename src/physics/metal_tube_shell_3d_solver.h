// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class TubeLoadingMode : std::uint8_t {
  PureBendingBrazierKink = 0,     // Pure bending -> Brazier (1927) ovalization + localized plastic kink
  TorsionDonnellHelicalTwist = 1, // Pure torsion -> Donnell (1933) 45-deg helical shell buckling + spiral tear
  CombinedBendTwistAxial = 2,     // Coupled M-T-N von Mises yield surface + helical tilted kink
  AxialCrushConcertinaDiamond = 3,// Progressive axial folding: Alexander (1960) rings vs diamond lobes
  TransverseDentImpact = 4,       // Wierzbicki-Suh (1988) lateral bumper/wedge dent + moment knockdown
  PressurizedHydroBend = 5,       // Internal pressure hydroforming stabilization vs vacuum implosion
  CompleteDuctileTearSnap = 6,    // Severe overload -> Johnson-Cook / Cockcroft-Latham complete split
};

enum class TubeCrossSection : std::uint8_t {
  CircularTube = 0,
  SquareHollowShs = 1,
  OctagonalTaperedMast = 2,
};

enum class TubeAlloyPreset : std::uint8_t {
  SteelS235Galv = 0,
  SteelS355Struct = 1,
  Steel4130Chromoly = 2,
  Al6061T6 = 3,
  CopperCuDhp = 4,
  TitaniumGrade9 = 5,
  Stainless304L = 6,
  BrassC260 = 7,
};

struct TubeAlloyProps {
  const char* id = "s235_galv";
  const char* name = "S235 Galvanized Steel";
  double youngs_gpa = 210.0;
  double poisson = 0.30;
  double yield_mpa = 235.0;
  double uts_mpa = 380.0;
  double density_kg_m3 = 7850.0;
  double fracture_strain = 0.34;
  double hardening_n = 0.21;
  std::uint32_t base_hex = 0x9aa4aeu;
};

struct MetalTubeConfig {
  TubeLoadingMode mode = TubeLoadingMode::PureBendingBrazierKink;
  TubeCrossSection section = TubeCrossSection::CircularTube;
  TubeAlloyPreset alloy = TubeAlloyPreset::SteelS235Galv;
  double outer_diameter_mm = 60.0;   // [25 .. 220 mm] (DriveSim sign post default: 60 mm)
  double wall_thickness_mm = 2.2;    // [0.8 .. 12.0 mm]
  double length_m = 1.80;            // [0.60 .. 7.20 m]
  double top_diameter_ratio = 1.0;   // 1.0 uniform, <1.0 tapered mast (e.g. 0.67 lamppost)
  double load_intensity_01 = 0.75;   // Normalized external load/stroke [0.05 .. 1.60]
  double twist_ratio = 0.35;         // Torsion mixing ratio for combined/tear modes [0 .. 1.5]
  double internal_pressure_mpa = 0.0;// [-10 .. +40 MPa] (negative = external vacuum)
  double dent_height_frac = 0.48;    // Axial location of lateral indenter/bumper [0.15 .. 0.85]
  double corrosion_loss_01 = 0.0;    // Wall thinning at ground line [0 .. 0.65]
};

struct TubeCurvePoint {
  double x = 0.0;
  double y = 0.0;
};

struct TubeRingKinematics {
  double s_frac = 0.0;         // [0 .. 1] along undeformed tube
  double cx = 0.0, cy = 0.0, cz = 0.0;
  double tx = 0.0, ty = 1.0, tz = 0.0;
  double nx = 1.0, ny = 0.0, nz = 0.0;
  double bx = 0.0, by = 0.0, bz = 1.0;
  double radius_m = 0.03;
  double ovalization_01 = 0.0; // Brazier cross-section flattening
  double twist_rad = 0.0;
  double dent_depth_m = 0.0;
  double wrinkle_amp_m = 0.0;
  double stress_ratio_01 = 0.0;
  double plastic_strain = 0.0;
  double damage_01 = 0.0;
  bool detached_upper = false; // True for rings above a complete ductile tear split
};

struct TubeShellMeshData {
  int n_axial = 0;
  int n_circ = 0;
  std::vector<float> positions;      // 3 * Nv
  std::vector<float> colors;         // 3 * Nv (PBR alloy tinted with von Mises / plasticity heatmap)
  std::vector<std::uint32_t> indices;
  double split_s_frac = -1.0;        // >0 when torn cleanly into two separate hollow halves
};

struct MetalTubeSummary {
  double sim_time_s = 0.0;
  double d_over_t = 0.0;
  double brazier_critical_moment_knm = 0.0;
  double plastic_moment_mp_knm = 0.0;
  double peak_bending_moment_knm = 0.0;
  double residual_moment_knm = 0.0;
  double donnell_critical_tau_mpa = 0.0;
  double peak_torque_knm = 0.0;
  double alexander_crush_force_kn = 0.0;
  double wierzbicki_dent_force_kn = 0.0;
  double max_ovalization_pct = 0.0;
  double max_kink_angle_deg = 0.0;
  double max_twist_angle_deg = 0.0;
  double max_dent_depth_mm = 0.0;
  double axial_shortening_mm = 0.0;
  double peak_von_mises_mpa = 0.0;
  double peak_plastic_strain = 0.0;
  double ductile_damage_01 = 0.0;
  double energy_absorbed_kj = 0.0;
  int buckle_lobe_count = 0;
  bool buckled_kink = false;
  bool fractured_split = false;
  std::string buckle_mode = "ELASTIC";
  std::string status = "READY";
};

[[nodiscard]] TubeLoadingMode parseTubeLoadingMode(std::string_view name) noexcept;
[[nodiscard]] TubeCrossSection parseTubeCrossSection(std::string_view name) noexcept;
[[nodiscard]] TubeAlloyPreset parseTubeAlloyPreset(std::string_view name) noexcept;
[[nodiscard]] TubeAlloyProps tubeAlloyProps(TubeAlloyPreset preset) noexcept;

/// Nonlinear Thin-Walled Metal Tube Shell Mechanics & Ductile Fracture Solver.
/// Implements Brazier (1927) bending ovalization & local kinking, Donnell (1933) torsional
/// helical buckling, Alexander (1960) & Abramowicz-Jones (1984) progressive axial folding,
/// Wierzbicki-Suh (1988) lateral indentation, internal pressure stabilization/implosion,
/// and Johnson-Cook / Cockcroft-Latham ductile tearing into two jagged hollow halves.
class MetalTubeShell3DSolver {
 public:
  explicit MetalTubeShell3DSolver(const MetalTubeConfig& cfg = {});

  void reset();
  void setConfig(const MetalTubeConfig& cfg);
  [[nodiscard]] MetalTubeSummary step(double dt_s);
  [[nodiscard]] TubeShellMeshData buildDeformedShellMesh(int n_axial = 32, int n_circ = 24) const;
  [[nodiscard]] std::string statusJson() const;

  // Analytical reference solutions for Experimental V&V benchmarks (VV-151 .. VV-158)
  [[nodiscard]] static double analyticalBrazierCriticalMomentKnm(double E_gpa, double nu, double D_mm, double t_mm) noexcept;
  [[nodiscard]] static double analyticalPlasticMomentKnm(double sy_mpa, double D_mm, double t_mm) noexcept;
  [[nodiscard]] static double analyticalDonnellTorsionTauMpa(double E_gpa, double nu, double D_mm, double t_mm, double L_m) noexcept;
  [[nodiscard]] static double analyticalPlasticTorqueKnm(double sy_mpa, double D_mm, double t_mm) noexcept;
  [[nodiscard]] static double analyticalAlexanderCrushForceKn(double sy_mpa, double D_mm, double t_mm) noexcept;
  [[nodiscard]] static double analyticalAlexanderHalfWaveMm(double D_mm, double t_mm) noexcept;
  [[nodiscard]] static double analyticalWierzbickiDentForceKn(double sy_mpa, double D_mm, double t_mm, double dent_mm) noexcept;
  [[nodiscard]] static double analyticalVacuumCollapseMpa(double E_gpa, double nu, double D_mm, double t_mm) noexcept;

  [[nodiscard]] const MetalTubeConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const MetalTubeSummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::vector<TubeRingKinematics>& rings() const noexcept { return rings_; }
  [[nodiscard]] const std::vector<TubeCurvePoint>& momentCurvatureCurve() const noexcept { return mk_curve_; }
  [[nodiscard]] const std::vector<TubeCurvePoint>& torqueTwistCurve() const noexcept { return tf_curve_; }

 private:
  void recomputeState(double progress_01);

  MetalTubeConfig cfg_{};
  double time_s_ = 0.0;
  double progress_01_ = 0.0;
  MetalTubeSummary summary_{};
  std::vector<TubeRingKinematics> rings_;
  std::vector<TubeCurvePoint> mk_curve_;
  std::vector<TubeCurvePoint> tf_curve_;
};

}  // namespace ms
