// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include "physics/metal_tube_shell_3d_solver.h"

#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class BridgeArchType : std::uint8_t {
  BeamBoxGirder = 0,       // Continuous box-girder beam bridge (bending & shear)
  WarrenTruss = 1,         // Alternating compression/tension equilateral truss
  PrattTruss = 2,          // Tension diagonals + compression verticals (classic steel)
  HoweTruss = 3,           // Compression diagonals + tension verticals (timber/iron)
  StoneMasonryArch = 4,    // Compression-only Roman voussoir arch (4-hinge failure)
  TiedArchBowstring = 5,   // Parabolic steel arch + tension deck tie (zero abutment thrust)
  CantileverTruss = 6,     // Forth-style twin diamond cantilevers + suspended center span
  SuspensionCatenary = 7,  // Twin pylons + parabolic tension-only main cables & hangers
  CableStayedFan = 8,      // Twin pylons + radiating fan stays + axial deck compression
  FloatingPontoon = 9,     // Buoyant water-supported ribbon/pontoon bridge (Archimedes)
  CustomDesigner = 10,     // Freeform interactive 3D Bridge Designer ("Build Your Own Bridge")
};

enum class BridgeMaterialKind : std::uint8_t {
  StructuralSteel = 0,     // S355 / AISI 4340 ductile steel
  ReinforcedConcrete = 1,  // C40/50 + steel rebar
  GlulamTimber = 2,        // GL28h engineered timber
  StoneMasonry = 3,        // Granite / fired brick (high compression, near-zero tension!)
  CastIron = 4,            // Historic brittle cast iron (high C, lower T)
  CfrpComposite = 5,       // Ultra-light high-strength carbon fiber
};

enum class BridgeLoadScenario : std::uint8_t {
  MovingConvoy = 0,        // Rolling 65t MBT / 80t articulated truck / 240t freight train
  OverloadRamp = 1,        // Progressive load ramp to buckling & sequential collapse
  WindFlutter = 2,         // Crosswind vortex shedding & Tacoma-style torsional flutter
  SeismicQuake = 3,        // Horizontal + vertical ground acceleration (PGA)
  ShipPierImpact = 4,      // Heavy vessel strike on river pier -> asymmetric collapse
  CableMemberSnap = 5,     // Sudden severing of primary cable/chord to test redundancy
  FloodIceScour = 6,       // 2-Way FSI river flood surge + ice/log floes + pier foundation scour!
};

enum class BridgeMemberRole : std::uint8_t {
  DeckGirder = 0,
  TopChord = 1,
  Diagonal = 2,
  Vertical = 3,
  ArchRib = 4,
  PylonPier = 5,
  TensionCable = 6,
  HangerStay = 7,
  LateralBrace = 8,
  PontoonFloat = 9,
};

struct BridgeNode3D {
  int id = 0;
  double x = 0.0, y = 0.0, z = 0.0;        // Current 3D world coords (meters, span along X, up Y, width Z)
  double x0 = 0.0, y0 = 0.0, z0 = 0.0;     // Undeformed reference coords (m)
  double vx = 0.0, vy = 0.0, vz = 0.0;     // Velocity (m/s)
  double theta_z = 0.0;                    // 6-DOF beam nodal rotation around Z (rad)
  double mass_kg = 5000.0;
  bool fixed = false;                      // Abutment / foundation fixed support
  bool is_deck = false;                    // Carries moving traffic wheels
  bool is_pontoon = false;                 // Receives Archimedes water buoyancy
  bool is_pier_base = false;               // Susceptible to ship impact & hydrodynamic scour
  int span_col = 0;                        // Deck station index along span
};

struct BridgeMember3D {
  int id = 0;
  int node_a = 0;
  int node_b = 0;
  BridgeMemberRole role = BridgeMemberRole::DeckGirder;
  double rest_len_m = 4.0;
  double area_m2 = 0.08;
  double inertia_m4 = 0.002;
  double axial_force_kn = 0.0;             // > 0 Tension (cyan/blue), < 0 Compression (orange/red)
  double stress_mpa = 0.0;                 // Signed axial + bending-equivalent stress (MPa)
  double moment_knm = 0.0;                 // Timoshenko bending moment M(x) (kN*m)
  double shear_kn = 0.0;                   // Transverse shear force V(x) (kN)
  double plastic_mp_knm = 450.0;           // Plastic hinge capacity M_p = Z_p * sigma_y (kN*m)
  double euler_crit_mpa = 200.0;           // Critical Euler buckling stress (MPa)
  double utilization = 0.0;                // |stress| / allowable capacity (0..1.5+)
  double damage = 0.0;                     // 0 intact .. 1 failed/snapped
  bool tension_only = false;               // Cables/hangers cannot resist compression
  bool compression_only = false;           // Stone arch voussoirs have near-zero tension
  bool plastic_hinge = false;              // True when |M| >= M_p (6-DOF Timoshenko plastic hinge!)
  bool buckled = false;
  bool broken = false;
};

/// Real 6-DOF tumbling rigid-body debris fragment spawned when a structural member fractures!
struct BridgeDebrisFragment3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double wx = 0.0, wy = 0.0, wz = 0.0;
  double len_m = 2.0;
  BridgeMemberRole role = BridgeMemberRole::DeckGirder;
  bool splashed = false;
};

/// 3D water splash, steel spark, and concrete fracture dust particle!
struct BridgeSplashParticle3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double life_s = 0.0;
  double max_life_s = 1.2;
  int kind = 0;  // 0=water splash (cyan-white), 1=steel spark (amber-white), 2=concrete dust (gray)
};

/// Floating river ice floe / flood log impacting bridge piers in 2-Way FSI FloodIceScour!
struct BridgeRiverFloe3D {
  double x = 0.0, y = -5.5, z = 0.0;
  double vx = 0.0, vz = 4.5;
  double sx = 3.2, sz = 2.4;
  int kind = 0;  // 0=ice floe, 1=flood log
};

/// Multi-node elastic whipping snapped steel cable / hanger recoiling from rupture!
struct BridgeWhipCable3D {
  static constexpr int kPts = 6;
  int anchor_node = -1;               // Intact bridge node this severed half remains attached to
  double seg_len_m = 0.8;
  double radius_m = 0.14;
  double age_s = 0.0;
  std::array<double, kPts> px{};
  std::array<double, kPts> py{};
  std::array<double, kPts> pz{};
  std::array<double, kPts> vx{};
  std::array<double, kPts> vy{};
  std::array<double, kPts> vz{};
  bool is_main_cable = false;
  bool splashed = false;
};

/// Real 6-DOF tumbling broken paved asphalt roadway deck slab plunging into the river!
struct BridgeDeckChunk3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double wx = 0.0, wy = 0.0, wz = 0.0;
  double len_m = 3.0;
  double width_m = 6.4;
  bool splashed = false;
};

/// Expanding concentric white-water ripple ring spawned on river surface on debris/vehicle/deck impact!
struct BridgeWaterRipple3D {
  double x = 0.0, z = 0.0;
  double radius_m = 1.0;
  double max_radius_m = 12.0;
  double age_s = 0.0;
  double max_age_s = 3.0;
};

/// Multi-axle articulated vehicle unit (65t MBT, 80t Tractor+Trailer, or 4-Car 240t Freight Train).
struct BridgeVehicle3D {
  double x = -18.0;
  double y = 0.6;
  double z = 0.0;
  double pitch_rad = 0.0;
  double speed_m_s = 12.0;
  double mass_tons = 65.0;
  double length_m = 6.5;
  int vehicle_kind = 0;    // 0=65t Tracked MBT, 1=80t Articulated Truck, 2=240t Freight Train Car
  int unit_index = 0;      // 0=lead tractor/tank/loco, 1..3=trailer/freight cars
  bool fallen = false;
  bool splashed = false;
  double vy = 0.0;
};

struct BridgeMechanicsConfig {
  BridgeArchType type = BridgeArchType::WarrenTruss;
  BridgeMaterialKind material = BridgeMaterialKind::StructuralSteel;
  BridgeLoadScenario scenario = BridgeLoadScenario::MovingConvoy;
  int vehicle_kind = 0;                    // 0=65t MBT, 1=80t Articulated Semi, 2=240t 4-Car Train
  double span_m = 48.0;                    // Total clear span (24..120 m)
  double live_load_tons = 65.0;            // Vehicle / overload mass (10..300 t)
  double hazard_intensity = 0.45;          // Wind, PGA, impact, or flood surge intensity (0..1.8)
};

struct BridgeMechanicsSummary {
  double sim_time_s = 0.0;
  double span_m = 48.0;
  int node_count = 0;
  int member_count = 0;
  int broken_members = 0;
  int buckled_members = 0;
  int plastic_hinges = 0;
  int debris_count = 0;
  int splash_count = 0;
  int whip_cable_count = 0;
  int deck_chunk_count = 0;
  int ripple_count = 0;
  int tension_members = 0;
  int compression_members = 0;
  double max_tension_mpa = 0.0;
  double max_compression_mpa = 0.0;
  double max_moment_knm = 0.0;
  double max_shear_kn = 0.0;
  double max_deflection_mm = 0.0;
  double min_safety_factor = 5.0;
  double fundamental_freq_hz = 1.8;
  double total_mass_tons = 0.0;
  double cable_horiz_tension_kn = 0.0;
  double pontoon_draft_mm = 0.0;
  double pier_scour_depth_m = 0.0;
  double water_level_y = -5.5;
  bool collapsed = false;
  std::string failure_mode = "INTACT";
};

[[nodiscard]] BridgeArchType parseBridgeArchType(std::string_view name) noexcept;
[[nodiscard]] BridgeMaterialKind parseBridgeMaterialKind(std::string_view name) noexcept;
[[nodiscard]] BridgeLoadScenario parseBridgeLoadScenario(std::string_view name) noexcept;
[[nodiscard]] const char* bridgeArchTypeLabel(BridgeArchType type) noexcept;

/// True 3D Multi-Type Bridge Structural Mechanics 2.0 Solver:
/// 10 iconic bridge typologies + Custom Interactive Designer, 6-DOF Timoshenko bending &
/// plastic hinges M_p, real 6-DOF tumbling debris fragments + water splashes, multi-axle
/// articulated convoys (MBT / 80t Semi / 4-Car Train), 2-Way FSI river flood/ice/scour,
/// and .msbridge.json save/load.
class BridgeMechanics3DSolver {
 public:
  explicit BridgeMechanics3DSolver(const BridgeMechanicsConfig& cfg = {});

  void configure(const BridgeMechanicsConfig& cfg);
  /// Update dynamic loads (vehicle mass, vehicle kind, hazard intensity, scenario) live WITHOUT resetting damage!
  void setLiveLoads(BridgeLoadScenario scenario, double live_load_tons, double hazard_intensity, int vehicle_kind = -1);
  void reset();
  [[nodiscard]] BridgeMechanicsSummary step(double dt_s);

  /// Interactively sever a member by index (spawns 2 real 6-DOF tumbling debris beams + sparks!).
  bool severMember(int member_idx);
  /// Sever the highest-stressed primary tension cable, chord, or pier to test redundancy.
  int severCriticalMember();
  /// Launch a fresh multi-axle heavy vehicle / articulated truck / 4-car freight train across the deck.
  void spawnHeavyVehicle(double mass_tons, double speed_m_s, int vehicle_kind = -1);

  /// Interactive 3D Bridge Designer tools (add real piers, arch ribs, stay cables, truss bracing on the fly!)
  int addCustomReinforcement(int kind);  // 0=River Pier, 1=Overhead Arch Rib, 2=Stay Cable Fan, 3=Truss Chords
  [[nodiscard]] std::string exportBridgeJson() const;
  bool importBridgeJson(std::string_view json_text);

  /// Analytical reference formulas for V&V 4.0 verification:
  [[nodiscard]] static double analyticalBeamMidspanDeflectionMm(
      double span_m, double point_load_n, double dist_load_n_m, double E_pa, double I_m4) noexcept;
  [[nodiscard]] static double analyticalParabolicCableTensionKn(
      double span_m, double sag_m, double dist_load_kn_m) noexcept;
  [[nodiscard]] static double analyticalEulerBucklingMpa(
      double E_gpa, double len_m, double radius_gyration_m, double k_eff = 1.0) noexcept;
  [[nodiscard]] static double analyticalPlasticHingeMomentKnm(
      double section_b_m, double section_h_m, double sigma_y_mpa) noexcept;

  [[nodiscard]] const BridgeMechanicsConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<BridgeNode3D>& nodes() const noexcept { return nodes_; }
  [[nodiscard]] const std::vector<BridgeMember3D>& members() const noexcept { return members_; }
  [[nodiscard]] const std::vector<BridgeVehicle3D>& vehicles() const noexcept { return vehicles_; }
  [[nodiscard]] const std::vector<BridgeDebrisFragment3D>& debris() const noexcept { return debris_; }
  [[nodiscard]] const std::vector<BridgeSplashParticle3D>& splashes() const noexcept { return splashes_; }
  [[nodiscard]] const std::vector<BridgeRiverFloe3D>& riverFloes() const noexcept { return floes_; }
  [[nodiscard]] const std::vector<BridgeWhipCable3D>& whipCables() const noexcept { return whip_cables_; }
  [[nodiscard]] const std::vector<BridgeDeckChunk3D>& deckChunks() const noexcept { return deck_chunks_; }
  [[nodiscard]] const std::vector<BridgeWaterRipple3D>& waterRipples() const noexcept { return water_ripples_; }
  [[nodiscard]] TubeShellMeshData buildWhippingCablesMesh() const;
  [[nodiscard]] bool bargeActive() const noexcept { return barge_active_; }
  [[nodiscard]] double bargeX() const noexcept { return barge_x_; }
  [[nodiscard]] double bargeZ() const noexcept { return barge_z_; }
  [[nodiscard]] double bargeYaw() const noexcept { return barge_yaw_; }
  [[nodiscard]] const BridgeMechanicsSummary& lastSummary() const noexcept { return summary_; }
  [[nodiscard]] std::string statusJson() const;

 private:
  struct MatProp {
    double e_pa;
    double rho_kg_m3;
    double sig_t_mpa;
    double sig_c_mpa;
    bool brittle;
  };

  static MatProp materialProps(BridgeMaterialKind m) noexcept;
  int addNode(double x, double y, double z, bool fixed, bool is_deck, bool is_pontoon = false, int col = 0);
  int addMember(int a, int b, BridgeMemberRole role, double area_m2, double inertia_m4,
                bool tension_only = false, bool compression_only = false);
  void spawnDebrisForMember(const BridgeMember3D& m);
  void spawnWhipCableForMember(const BridgeMember3D& m);
  void spawnDeckChunkForBay(int col_idx);
  void spawnWaterRipple(double x, double z, double max_radius_m);
  void spawnSplashBurst(double x, double y, double z, int kind, int count);
  void buildBridgeTopology();
  void recomputeNodeMasses();

  BridgeMechanicsConfig cfg_;
  double time_s_ = 0.0;
  double base_water_y_ = -5.5;
  double water_level_y_ = -5.5;
  double canyon_floor_y_ = -11.5;
  double sag_or_rise_m_ = 6.0;
  double deck_width_m_ = 6.4;
  double pier_scour_m_ = 0.0;
  bool impact_triggered_ = false;
  bool snap_triggered_ = false;
  bool barge_active_ = false;
  double barge_x_ = -8.0;
  double barge_z_ = -26.0;
  double barge_vz_ = 14.0;
  double barge_yaw_ = 0.0;
  double barge_impact_time_s_ = -1.0;
  std::vector<bool> bay_slab_spawned_;
  std::vector<BridgeNode3D> nodes_;
  std::vector<BridgeMember3D> members_;
  std::vector<BridgeVehicle3D> vehicles_;
  std::vector<BridgeDebrisFragment3D> debris_;
  std::vector<BridgeSplashParticle3D> splashes_;
  std::vector<BridgeRiverFloe3D> floes_;
  std::vector<BridgeWhipCable3D> whip_cables_;
  std::vector<BridgeDeckChunk3D> deck_chunks_;
  std::vector<BridgeWaterRipple3D> water_ripples_;
  BridgeMechanicsSummary summary_{};
};

}  // namespace ms
