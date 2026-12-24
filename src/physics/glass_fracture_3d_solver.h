// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

/// Six physically distinct real-world glass & glazing systems (directly reusable by DriveSim
/// `src/render/windscreen.h`, `src/render/stopmodels.cpp`, `src/render/headlights.cpp`).
enum class GlassMaterialKind : std::uint8_t {
  LaminatedWindshieldVsg = 0,     // ECE R43 2.1+0.76 PVB+2.1 mm crowned auto windshield (spiderweb + PVB bulge)
  TemperedAutoSideEsg = 1,        // EN 12150 / ECE R43 5-10 mm thermally toughened (supersonic Voronoi dice cascade)
  AnnealedFloatWindow = 2,        // 6 mm architectural/storefront soda-lime (large sharp radial daggers)
  ArmoredBulletproofBr7 = 3,      // 54 mm multi-layer glass + polycarbonate + TPU (Hertz cone + V50 arrest)
  ChemicallyTemperedGorilla = 4,  // Ion-exchanged aluminosilicate (sigma_comp = -820 MPa, DOL = 50 um)
  PolycarbonateHeadlightLens = 5, // 3.5 mm ductile automotive headlight / traffic lens (stress-whitening crazing)
};

enum class GlassImpactorKind : std::uint8_t {
  HighwayGravelStone = 0,    // 18 g sharp gravel @ 120 km/h (10 J, r = 4 mm) -> classic windshield stone chip
  CeramicSparkPlugTip = 1,   // 4 g Al2O3 shard @ 18 m/s (0.65 J, r = 0.3 mm) -> pierces ESG compressive skin!
  PedestrianHeadform45kg = 2,// Euro-NCAP 4.5 kg @ 40 km/h (278 J, r = 82 mm) -> deep spiderweb + PVB bulge
  HeavySteelPoleCorner = 3,  // 1200 J crash pole / corner -> rips laminated PVB open
  Rifle762ApBullet = 4,      // 9.5 g 7.62x51 AP @ 830 m/s (3270 J) -> tests BR7 ballistic V50 limit
  FrameRackingTwist = 5,     // Pure diagonal corner pinching (DriveSim A-pillar / bus shelter racking drift)
};

struct GlassFractureConfig {
  GlassMaterialKind glass = GlassMaterialKind::LaminatedWindshieldVsg;
  GlassImpactorKind impactor = GlassImpactorKind::PedestrianHeadform45kg;
  double width_m = 1.46;         // Metric pane width (DriveSim GlassShape::width; windshield ~1.46 m)
  double height_m = 0.84;        // Metric pane height (DriveSim GlassShape::height; windshield ~0.84 m)
  double thickness_mm = 5.0;     // Auto-adjusted per preset if <= 0, else user-clamped [2 .. 65 mm]
  double crown_depth_m = 0.085;  // Out-of-plane cylindrical windshield crown curvature (0 = flat architectural)
  double impact_u = 0.46;        // Normalized horizontal impact coordinate [0.10 .. 0.90]
  double impact_v = 0.48;        // Normalized vertical impact coordinate [0.10 .. 0.90]
  double energy_scale = 1.0;     // Multiplier on impactor kinetic energy / racking drift [0.15 .. 3.0]
  double temperature_c = 20.0;   // Ambient temperature [-30 .. +50 C] (embrittles PVB & polycarbonate in winter!)
  bool window_tint_film = false; // Optional polymer security/tint film holding tempered ESG shards together
};

struct GlassStrikeRecord {
  double u = 0.5;
  double v = 0.5;
  double energy_j = 10.0;
  double tip_radius_mm = 4.0;
  double strike_time_s = 0.0;
};

struct GlassPoly2D {
  double x = 0.0;
  double y = 0.0;
};

struct GlassShard3D {
  int id = 0;
  double cx = 0.0, cy = 0.0, cz = 0.0;        // Rest centroid on glass pane (local coordinates)
  double px = 0.0, py = 0.0, pz = 0.0;        // Current 3D world position
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double wx = 0.0, wy = 0.0, wz = 0.0;
  double area_cm2 = 1.0;
  double dist_from_hit_m = 0.0;
  double crack_arrival_s = 0.0;               // Real finite-speed crack wave arrival time!
  double bulge_z_m = 0.0;                     // PVB laminated membrane tenting displacement
  double hertz_white_01 = 0.0;                // Pulverized white Hertzian cone / stress-whitening factor
  bool cracked = false;
  bool detached = false;                      // True when flying free under gravity (ESG / float center / torn PVB)
  bool frame_wedged = false;                  // True for annealed float border daggers still trapped in frame
  std::vector<GlassPoly2D> local_poly;        // Exact convex 2D polygon relative to rest centroid!
};

struct GlassCrackSegment3D {
  float x0 = 0.0f, y0 = 0.0f, z0 = 0.0f;
  float x1 = 0.0f, y1 = 0.0f, z1 = 0.0f;
  double arrival_s = 0.0;
  bool is_concentric = false;
};

struct FracturedGlassMeshData {
  std::vector<float> positions;       // 3 * Nv (extruded 3D polygonal glass prisms: front, back, bright TIR side edges!)
  std::vector<float> colors;          // 3 * Nv
  std::vector<std::uint32_t> indices;
  std::vector<float> crack_line_pos;  // 6 * Nseg (luminous silver-white TIR crack network!)
  std::vector<float> crack_line_col;  // 6 * Nseg
};

struct GlassFractureSummary {
  double sim_time_s = 0.0;
  double crack_wave_speed_m_s = 1500.0;
  double crack_front_radius_m = 0.0;
  double impact_energy_j = 0.0;
  double hertz_peak_stress_mpa = 0.0;
  double surface_prestress_mpa = 0.0;
  double stored_strain_energy_j = 0.0;
  double max_pvb_bulge_mm = 0.0;
  double driver_view_obscuration_pct = 0.0;  // DriveSim `windscreen.h` >60% `noView` metric!
  double total_crack_length_m = 0.0;
  double mean_shard_area_cm2 = 0.0;
  int en12150_dice_per_50mm_sq = 0;          // EN 12150 safety count (>=40 required for tempered ESG!)
  int total_shards = 0;
  int cracked_shards = 0;
  int detached_shards = 0;
  int frame_wedged_daggers = 0;
  int strike_count = 0;
  bool fracture_initiated = false;
  bool pvb_membrane_torn = false;
  bool perforated = false;
  int behind_glass_spall_count = 0;
  double impactor_z_m = -1.2;
  std::string glass_name = "ECE R43 Laminated Windshield (VSG/PVB)";
  std::string fracture_pattern = "INTACT";
  std::string status = "INTACT";
};

[[nodiscard]] GlassMaterialKind parseGlassMaterialKind(std::string_view name) noexcept;
[[nodiscard]] GlassImpactorKind parseGlassImpactorKind(std::string_view name) noexcept;

/// Realistic Multi-Type Polygonal Glass Fracture & Crack Propagation 3D Solver.
/// Generates exact Sutherland-Hodgman clipped Voronoi mosaics (Tempered ESG / Gorilla) and
/// radial-concentric spiderweb polygonal meshes (Laminated VSG/PVB Windshield, Annealed Float,
/// Armored BR7, Polycarbonate), complete with finite-speed Rayleigh/Yoffe crack-wave propagation,
/// bright Total Internal Reflection (TIR) bevel crack edges, PVB membrane tenting/tearing,
/// DriveSim `GlassShape` UV multi-strike API, and `driver_view_obscuration_pct` (`noView`).
class GlassFracture3DSolver {
 public:
  explicit GlassFracture3DSolver(const GlassFractureConfig& cfg = {});

  void reset();
  void setConfig(const GlassFractureConfig& cfg);

  /// Trigger an additional interactive strike at normalized UV `(u, v) in [0, 1]^2`
  /// (directly compatible with DriveSim `WindscreenView` / `GlassShape` UV coordinates!).
  void strikeUv(double u, double v, double energy_j = -1.0, double tip_radius_mm = -1.0);

  /// Apply pure diagonal frame racking drift (DriveSim A-pillar crash twist / bus shelter drift).
  void applyFrameRacking(double drift_mm);

  [[nodiscard]] GlassFractureSummary step(double dt_s);
  [[nodiscard]] FracturedGlassMeshData buildFracturedGlassMesh() const;
  [[nodiscard]] std::string statusJson() const;

  // Analytical fracture mechanics reference solutions for Experimental V&V 7.5 (VV-176 .. VV-185)
  [[nodiscard]] static double analyticalGriffithStressMpa(double k_ic_mpa_sqrtm, double flaw_um, double geom_y = 1.12) noexcept;
  [[nodiscard]] static double analyticalRayleighSpeedMs(double E_gpa, double nu, double rho_kg_m3) noexcept;
  [[nodiscard]] static double analyticalYoffeBranchSpeedMs(double E_gpa, double nu, double rho_kg_m3) noexcept;
  [[nodiscard]] static double analyticalHertzContactMpa(double force_n, double tip_radius_mm, double E_glass_gpa, double nu_glass,
                                                        double E_imp_gpa, double nu_imp) noexcept;
  [[nodiscard]] static double analyticalTemperedStrainEnergyDensityJm3(double sigma_core_mpa, double E_gpa, double nu) noexcept;

  [[nodiscard]] const GlassFractureConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const GlassFractureSummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::vector<GlassShard3D>& shards() const noexcept { return shards_; }
  [[nodiscard]] const std::vector<GlassCrackSegment3D>& crackSegments() const noexcept { return cracks_; }
  [[nodiscard]] const std::vector<GlassStrikeRecord>& strikes() const noexcept { return strikes_; }

 private:
  void resolveMaterialProps();
  void buildPolygonalTessellation();
  void buildVoronoiMosaic(double hit_x, double hit_y, int target_cells);
  void buildSpiderwebPolygons(double hit_x, double hit_y, int n_spokes, int n_rings, bool jagged_float);
  double crownZ(double x) const noexcept;
  void evaluateImpactPhysics(const GlassStrikeRecord& st);

  GlassFractureConfig cfg_{};
  GlassFractureSummary summary_{};
  std::vector<GlassShard3D> shards_;
  std::vector<GlassCrackSegment3D> cracks_;
  std::vector<GlassStrikeRecord> strikes_;

  // Resolved glass constitutive parameters
  double E_gpa_ = 70.0;
  double nu_ = 0.22;
  double rho_ = 2500.0;
  double k_ic_ = 0.75;
  double thick_m_ = 0.005;
  double surf_comp_mpa_ = 0.0;
  double core_tens_mpa_ = 0.0;
  double pvb_tear_j_ = 480.0;
  double v50_ms_ = 0.0;

  double time_s_ = 0.0;
  double impact_t_s_ = 0.08;
  double racking_drift_mm_ = 0.0;
  bool primary_hit_done_ = false;
};

}  // namespace ms
