#pragma once

#include <array>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

/// Scene 145 (Tab #101): Smartphone Lens Shape Atlas & Stray-Light Ghost Lab.
/// Every classic singlet form factor traced with a real meridional Snell fan, so the
/// spherical-aberration / coma / astigmatism ranking comes out of the physics instead of
/// being asserted by hand. This is the "lenses of every shape" companion to Scene 122,
/// which only fixes one 7P flagship prescription.
enum class LensShapeScenario : int {
  BiconvexSymmetric = 0,      // q = 0  : the textbook default, equal radii both sides
  PlanoconvexCurvedFirst = 1, // q = +1 : curved surface faces the object (classic best form)
  PlanoconvexFlatFirst = 2,   // q = -1 : flat surface faces the object (worst form)
  PositiveMeniscus = 3,       // q ~ +2 : both surfaces bow the same way
  BallLensSphere = 4,         // A full glass sphere: f = nR / (2(n-1))
  BestFormAsphere = 5,        // Conic-optimised surface that nulls third-order spherical aberration
  // Diverging counterparts: the negative elements that sit in front of every ultrawide and
  // telephoto phone group. Same tracer, negative focal length, opposite-signed aberration.
  BiconcaveSymmetric = 6,     // q = 0  : the textbook diverging default
  PlanoconcaveFlatFirst = 7,  // q = -1 : flat surface faces the object (the worst diverging form)
  NegativeMeniscus = 8,       // q = +2 : both surfaces bow the same way, strongly diverging
};

enum class LensGlassKind : int {
  CrownCOP = 0,   // Zeonex E48R-class cyclo-olefin polymer, nd = 1.5311, Vd = 56.0
  FlintOKP4 = 1,  // OKP4 high-index optical plastic, nd = 1.6355, Vd = 23.9
  Sapphire = 2,   // Cover sapphire, nd = 1.7682, Vd = 72.2
  NBK7 = 3,       // Schott N-BK7 glass, nd = 1.5168, Vd = 64.2
};

[[nodiscard]] LensShapeScenario parseLensShapeScenario(std::string_view name) noexcept;
[[nodiscard]] LensGlassKind parseLensGlassKind(std::string_view name) noexcept;
[[nodiscard]] std::string lensShapeScenarioName(LensShapeScenario s);
[[nodiscard]] double evalLensGlassIndex(LensGlassKind kind, double lambda_um) noexcept;
[[nodiscard]] double evalLensGlassAbbe(LensGlassKind kind) noexcept;

/// Exact thick-lens paraxial power: 1/f = (n-1)(c1 - c2) + (n-1)^2 d c1 c2 / n.
/// Returns 0 for a flat plate, negative for a diverging element.
[[nodiscard]] double evalThickLensPower(double c1, double c2, double thickness_mm, double n) noexcept;

/// Even asphere sag z(r) with a conic term and two even polynomial corrections.
[[nodiscard]] double evalConicAsphereSag(double r_mm, double c_inv_mm, double conic_k, double a4, double a6) noexcept;

/// Conic constant that nulls third-order spherical aberration for a plano-convex singlet
/// used at infinite conjugates: k = -1/n^2.
[[nodiscard]] double evalSphericalNullingConic(double n) noexcept;

struct LensShapeConfig {
  LensShapeScenario scenario = LensShapeScenario::BiconvexSymmetric;
  LensGlassKind glass = LensGlassKind::CrownCOP;
  double focal_length_mm = 4.20;   // Target paraxial focal length (2.0 .. 12.0)
  double f_number = 2.20;          // Working f/# that sets the marginal ray height (1.4 .. 8.0)
  double thickness_mm = 1.50;      // Centre thickness (0.35 .. 3.20)
  double field_angle_deg = 0.0;    // Half field angle for coma / astigmatism (-20 .. +20)
  double wavelength_nm = 587.6;    // Design wavelength (d-line by default)
  bool ar_coated = true;           // Quarter-wave MgF2 AR stack vs bare Fresnel surfaces
  bool show_ghosts = false;        // Trace the double-reflection stray-light path
  bool aspheric = false;           // Allow the even-asphere polynomial terms to act
};

struct LensShapeSurface {
  double radius_mm = 0.0;      // Signed radius of curvature (0 = plane)
  double conic_k = 0.0;
  double a4 = 0.0;
  double a6 = 0.0;
  double semi_aperture_mm = 0.0;
  double sag_edge_mm = 0.0;    // Axial sag at the clear aperture edge
  bool curved_toward_object = false;
};

struct LensShapeRay {
  double height_mm = 0.0;               // Launch height at the front surface
  double field_deg = 0.0;
  bool meridional = true;
  std::vector<std::array<float, 3>> points_mm;
  double axial_intercept_mm = 0.0;      // Crossing of the optical axis after the last surface
  bool reached_axis = false;
  bool total_internal_reflection = false;
  double transmittance = 1.0;
};

struct LensShapeSummary {
  std::string scenario_name;
  std::string glass_name;
  double refractive_index = 1.5311;
  double abbe_number = 56.0;
  double focal_length_mm = 4.20;        // Paraxial (thick-lens) focal length
  double back_focal_distance_mm = 0.0;  // Last vertex -> paraxial focus
  double front_radius_mm = 0.0;
  double back_radius_mm = 0.0;
  double centre_thickness_mm = 1.50;
  double shape_factor_q = 0.0;          // (c1 + c2) / (c1 - c2)
  double marginal_height_mm = 0.0;
  double numeric_aperture = 0.0;
  double lsa_mm = 0.0;                  // Longitudinal spherical aberration, marginal-minus-paraxial
  double solved_conic_k = 0.0;          // Numerically optimised conic constant (best-form only)
  double third_order_conic_k = 0.0;     // Analytic -1/n^2 third-order prediction, for comparison
  double lsa_waves = 0.0;               // Same error expressed at the design wavelength
  double best_form_ratio = 1.0;         // LSA normalised to the best form in the same atlas
  double coma_um = 0.0;                 // Off-axis coma blur at the field angle
  double astigmatism_mm = 0.0;          // Tangential-minus-sagittal focus separation
  double field_curvature_mm = 0.0;
  double airy_diameter_um = 0.0;
  double diffraction_mtf50_lpmm = 0.0;
  double mtf50_lpmm = 0.0;              // Aberration-limited MTF50
  double strehl_ratio = 0.0;            // Maréchal estimate from the RMS wavefront error
  double rms_wavefront_waves = 0.0;
  double transmission_pct = 96.0;
  double ghost_energy_pct = 0.0;
  double stray_light_ratio = 0.0;
  int surface_count = 2;
  int rays_traced = 0;
  int rays_reaching_axis = 0;
  double sim_time_s = 0.0;
  bool conic_null_active = false;
  bool spherical_aberration_nulled = false;
  bool all_finite = true;
};

/// Scene 145: pure C++26 meridional Snell tracing across the whole singlet shape atlas.
class LensShapeAtlasGhost3DSolver {
 public:
  static constexpr int kFanRays = 15;
  static constexpr int kFieldRays = 5;

  explicit LensShapeAtlasGhost3DSolver(const LensShapeConfig& cfg = {});
  LensShapeAtlasGhost3DSolver(const LensShapeConfig& cfg, int warmup_frames);

  void reset(const LensShapeConfig& cfg);
  void updateLiveControls(const LensShapeConfig& cfg);
  void step(double dt_s);

  [[nodiscard]] const LensShapeConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const LensShapeSummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::vector<LensShapeRay>& rays() const noexcept { return rays_; }
  [[nodiscard]] const std::vector<LensShapeSurface>& surfaces() const noexcept { return surfaces_; }

  /// Meridional trace of a ray that enters parallel to the axis at `height_mm`.
  /// Returns the axial intercept after the last surface; `NaN` when the ray is trapped.
  [[nodiscard]] double traceAxialIntercept(double height_mm) const;

  /// Full path including surface intersections, for the 3D bridge to draw.
  [[nodiscard]] LensShapeRay traceRay(double height_mm, double field_deg, bool meridional) const;

  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string shapeAtlasPlotJson() const;

 private:
  void buildShape();
  void traceFan();
  void updateMetrics();
  [[nodiscard]] double glassIndexAtDesignWavelength() const;
  [[nodiscard]] double fresnelLossPerSurface() const;
  /// Largest |y| the ray launched at `height_mm` reaches while crossing the two surfaces.
  /// Used to size the clear aperture so the marginal ray is never clipped. NaN on failure.
  [[nodiscard]] double marginalFootprint(double height_mm) const;

  LensShapeConfig cfg_{};
  LensShapeSummary summary_{};
  std::vector<LensShapeRay> rays_;
  std::vector<LensShapeSurface> surfaces_;
  double sim_time_s_ = 0.0;
};

}  // namespace ms
