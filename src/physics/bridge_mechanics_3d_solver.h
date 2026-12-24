// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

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
  MovingConvoy = 0,        // Rolling 80t truck convoy / 65t MBT crossing live deck
  OverloadRamp = 1,        // Progressive load ramp to buckling & sequential collapse
  WindFlutter = 2,         // Crosswind vortex shedding & Tacoma-style torsional flutter
  SeismicQuake = 3,        // Horizontal + vertical ground acceleration (PGA)
  ShipPierImpact = 4,      // Heavy vessel strike on river pier -> asymmetric collapse
  CableMemberSnap = 5,     // Sudden severing of primary cable/chord to test redundancy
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
  double mass_kg = 5000.0;
  bool fixed = false;                      // Abutment / foundation fixed support
  bool is_deck = false;                    // Carries moving traffic wheels
  bool is_pontoon = false;                 // Receives Archimedes water buoyancy
  bool is_pier_base = false;               // Susceptible to ship impact / scour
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
  double euler_crit_mpa = 200.0;           // Critical Euler buckling stress (MPa)
  double utilization = 0.0;                // |stress| / allowable capacity (0..1.5+)
  double damage = 0.0;                     // 0 intact .. 1 failed/snapped
  bool tension_only = false;               // Cables/hangers cannot resist compression
  bool compression_only = false;           // Stone arch voussoirs have near-zero tension
  bool buckled = false;
  bool broken = false;
};

struct BridgeVehicle3D {
  double x = -18.0;
  double y = 0.6;
  double z = 0.0;
  double pitch_rad = 0.0;
  double speed_m_s = 12.0;
  double mass_tons = 65.0;                 // 65t MBT or 80t heavy truck
  bool fallen = false;
  double vy = 0.0;
};

struct BridgeMechanicsConfig {
  BridgeArchType type = BridgeArchType::WarrenTruss;
  BridgeMaterialKind material = BridgeMaterialKind::StructuralSteel;
  BridgeLoadScenario scenario = BridgeLoadScenario::MovingConvoy;
  double span_m = 48.0;                    // Total clear span (24..120 m)
  double live_load_tons = 65.0;            // Vehicle / overload mass (10..300 t)
  double hazard_intensity = 0.45;          // Wind (x100 m/s), PGA (g), or impact factor (0..1.5)
};

struct BridgeMechanicsSummary {
  double sim_time_s = 0.0;
  double span_m = 48.0;
  int node_count = 0;
  int member_count = 0;
  int broken_members = 0;
  int buckled_members = 0;
  int tension_members = 0;
  int compression_members = 0;
  double max_tension_mpa = 0.0;
  double max_compression_mpa = 0.0;
  double max_deflection_mm = 0.0;
  double min_safety_factor = 5.0;
  double fundamental_freq_hz = 1.8;
  double total_mass_tons = 0.0;
  double cable_horiz_tension_kn = 0.0;     // Analytical / simulated H = w*L^2/(8*f)
  double pontoon_draft_mm = 0.0;
  bool collapsed = false;
  std::string failure_mode = "INTACT";
};

[[nodiscard]] BridgeArchType parseBridgeArchType(std::string_view name) noexcept;
[[nodiscard]] BridgeMaterialKind parseBridgeMaterialKind(std::string_view name) noexcept;
[[nodiscard]] BridgeLoadScenario parseBridgeLoadScenario(std::string_view name) noexcept;
[[nodiscard]] const char* bridgeArchTypeLabel(BridgeArchType type) noexcept;

/// True 3D Multi-Type Bridge Structural Mechanics & Progressive Collapse Solver:
/// Supports 10 iconic bridge typologies (Beam, Warren/Pratt/Howe Truss, Stone Arch,
/// Tied-Arch, Cantilever, Suspension, Cable-Stayed, Floating Pontoon) across 6 real
/// engineering materials and 6 dynamic loading/failure scenarios with Euler buckling,
/// tension-only cables, compression-biased masonry, Archimedes buoyancy, live moving
/// vehicles, and interactive member knockout.
class BridgeMechanics3DSolver {
 public:
  explicit BridgeMechanics3DSolver(const BridgeMechanicsConfig& cfg = {});

  void configure(const BridgeMechanicsConfig& cfg);
  /// Update dynamic loads (vehicle mass, hazard intensity, scenario) live WITHOUT resetting existing damage!
  void setLiveLoads(BridgeLoadScenario scenario, double live_load_tons, double hazard_intensity);
  void reset();
  [[nodiscard]] BridgeMechanicsSummary step(double dt_s);

  /// Interactively sever a member by index (e.g. from 3D Raycaster click or Cut button).
  bool severMember(int member_idx);
  /// Sever the highest-stressed primary tension cable, chord, or pier to test redundancy.
  int severCriticalMember();
  /// Launch a fresh heavy vehicle / tank across the deck.
  void spawnHeavyVehicle(double mass_tons, double speed_m_s);

  /// Analytical reference formulas for V&V 3.0+ verification:
  [[nodiscard]] static double analyticalBeamMidspanDeflectionMm(
      double span_m, double point_load_n, double dist_load_n_m, double E_pa, double I_m4) noexcept;
  [[nodiscard]] static double analyticalParabolicCableTensionKn(
      double span_m, double sag_m, double dist_load_kn_m) noexcept;
  [[nodiscard]] static double analyticalEulerBucklingMpa(
      double E_gpa, double len_m, double radius_gyration_m, double k_eff = 1.0) noexcept;

  [[nodiscard]] const BridgeMechanicsConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<BridgeNode3D>& nodes() const noexcept { return nodes_; }
  [[nodiscard]] const std::vector<BridgeMember3D>& members() const noexcept { return members_; }
  [[nodiscard]] const std::vector<BridgeVehicle3D>& vehicles() const noexcept { return vehicles_; }
  [[nodiscard]] const BridgeMechanicsSummary& lastSummary() const noexcept { return summary_; }
  [[nodiscard]] std::string statusJson() const;

 private:
  struct MatProp {
    double e_pa;
    double rho_kg_m3;
    double sig_t_mpa;    // Ultimate tensile strength
    double sig_c_mpa;    // Ultimate compressive strength
    bool brittle;
  };

  static MatProp materialProps(BridgeMaterialKind m) noexcept;
  int addNode(double x, double y, double z, bool fixed, bool is_deck, bool is_pontoon = false, int col = 0);
  int addMember(int a, int b, BridgeMemberRole role, double area_m2, double inertia_m4,
                bool tension_only = false, bool compression_only = false);
  void buildBridgeTopology();
  void recomputeNodeMasses();

  BridgeMechanicsConfig cfg_;
  double time_s_ = 0.0;
  double water_level_y_ = -5.0;
  double canyon_floor_y_ = -11.0;
  double sag_or_rise_m_ = 6.0;
  double deck_width_m_ = 6.4;
  bool impact_triggered_ = false;
  bool snap_triggered_ = false;
  std::vector<BridgeNode3D> nodes_;
  std::vector<BridgeMember3D> members_;
  std::vector<BridgeVehicle3D> vehicles_;
  BridgeMechanicsSummary summary_{};
};

}  // namespace ms
