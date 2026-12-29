// SPDX-License-Identifier: AGPL-3.0-only
//
// Scene 146 (Tab #102): Unscripted Millimeter-Scale WTC 1 / WTC 2 & Boeing 767-200ER
// 4-Stage Forensic Structural Multiphysics Simulator (NIST NCSTAR 1-1..1-8).
//
// ZERO scripted collapse triggers or hardcoded failure times:
//   Stage 1: Explicit 3D sub-element aircraft impact (Johnson-Cook dynamic severance,
//            airframe erosion, concrete slab crushing, SFRM stripping, Jet-A fuel spread).
//   Stage 2: 3D tube-in-tube + Hat-Truss + Vierendeel static equilibrium with vertical
//            column-line continuity across impact stories (verifies post-impact survival).
//   Stage 3: NIST NCSTAR 1-5 ventilation-controlled traveling compartment fire + window
//            glass thermal shatter + SFRM conduction + two-layer composite open-web truss
//            flexural-to-catenary pull-in + Fields & Fields creep + multi-story P-Delta
//            Engesser inelastic column buckling cascade.
//   Stage 4: Emergent 3D nonlinear progressive collapse vs honest structural arrest
//            (283-column plastic hinge ring energy + inelastic floor mass accretion +
//            upper-block rigid-body eccentric tilt torque).
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "physics/wtc_structural_catalog.h"

namespace ms {

enum class WtcMegasimScenario : std::uint8_t {
  Wtc1NorthAA11 = 0,         // WTC 1 (North) + AA Flight 11 (198 m/s, Fl 96, -10.6 pitch, -25 roll)
  Wtc2SouthUA175 = 1,        // WTC 2 (South) + UA Flight 175 (242 m/s, Fl 81, +7.2 m E offset, -38 roll, +13 yaw)
  ImpactOnlyNoFire = 2,      // Counterfactual: identical UA 175 impact with fires disabled (tests impact survival!)
  IntactSfrmFireproofing = 3,// Counterfactual: AA 11 impact + fire with undamaged SFRM (tests fireproofing role!)
  DesignBasisB707_1964 = 4,  // Historical 1964 Port Authority design basis: Boeing 707-320 @ 80.5 m/s (180 mph)
  ReinforcedArrestDemo = 5,  // Counterfactual: WTC 1 + 2.2x lower-story steel plastic capacity -> honest arrest @ Fl 66!
};

enum class WtcCollapseOutcome : std::uint8_t {
  Survived = 0,
  ArrestedAtLowerFloor = 1,
  ProgressiveCollapseToGrade = 2,
};

struct WtcMegasimConfig {
  WtcMegasimScenario scenario = WtcMegasimScenario::Wtc1NorthAA11;
  WtcTowerId tower_id = WtcTowerId::Wtc1North;
  WtcAircraftType aircraft_type = WtcAircraftType::Boeing767_200ER;

  double impact_speed_m_s = 198.0;     // 60 .. 280 m/s
  int impact_floor_1idx = 96;          // 65 .. 103
  double lateral_offset_m = -0.5;      // -16 .. +16 m along impacted face
  double pitch_deg = -10.6;            // negative = descending
  double roll_deg = -25.0;             // negative = left wing down
  double yaw_deg = 0.0;                // horizontal approach angle
  double fuel_mass_kg = 30000.0;       // 0 .. 40,000 kg Jet-A
  double base_sfrm_truss_mm = 28.0;    // 0 .. 65 mm CAFCO Blaze-Shield DC/F on floor trusses
  bool fire_enabled = true;
  bool sfrm_intact_override = false;   // Counterfactual: prevent impact SFRM dislodgement
  double dt_fire_s = 30.0;             // Stage 3 thermal-structural timestep [s] (10..60 s)
  double max_fire_min = 180.0;         // Max fire simulation horizon [min]
  double stage4_strength_scale = 1.0;  // Lower-story steel plastic hinge multiplier (1.0 = exact NIST steel)
  bool cutaway_mode = false;           // X-ray structural cutaway in 3D viewport
  double playback_speed = 1.0;         // Real-time visual playback multiplier
};

/// Single time-history telemetry sample from Stage 3 (fire/thermal/creep) or Stage 4 (collapse).
struct WtcHistorySample {
  double time_min = 0.0;
  double cap_to_weight_ratio = 2.5;
  double max_active_dcr = 0.35;
  double peak_truss_temp_c = 20.0;
  double peak_perim_temp_c = 20.0;
  double peak_core_temp_c = 20.0;
  double max_truss_sag_m = 0.0;
  double max_pull_in_kn = 0.0;
  double max_wall_bow_m = 0.0;
  int perim_cols_lost = 0;
  int core_cols_lost = 0;
  bool collapse_active = false;
  double collapse_elapsed_s = 0.0;
  double upper_drop_m = 0.0;
  double upper_tilt_deg = 0.0;
  int crush_front_floor_1idx = 110;
};

/// Compact per-snapshot thermal/damage field for smooth real-time 3D visualization playback.
struct WtcRenderSnapshot {
  double time_min = 0.0;
  std::array<float, kWtcFloors> floor_peak_temp_c{};
  std::array<float, kWtcFloors> floor_fire_intensity{};
  std::array<float, kWtcFloors> floor_bow_m{};
  std::array<float, kWtcFloors * 4> face_temp_c{};        // [fl * 4 + face]
  std::array<float, kWtcFloors * 4> face_loss_frac{};     // [fl * 4 + face] severed+buckled frac
  std::array<float, kWtcFloors * 4> face_bow_m{};         // [fl * 4 + face] inward bowing [m]
  std::array<float, kWtcFloors * 4> face_truss_sag_m{};   // [fl * 4 + face] truss sag [m]
  std::array<float, kWtcFloors> core_temp_c{};
  std::array<float, kWtcFloors> core_loss_frac{};
};

/// Dynamic 3D particle for fireball, turbulent fire/smoke plumes, aircraft debris & dust cloud.
struct WtcVisualParticle3D {
  float x = 0.0f;
  float y = 0.0f;
  float z = 0.0f;
  float vx = 0.0f;
  float vy = 0.0f;
  float vz = 0.0f;
  float radius = 1.0f;
  float temp_norm = 0.0f;  // 0 = dark dust/smoke, 0.5 = amber fire, 1.0 = white-hot fireball
  float age_s = 0.0f;
  float max_age_s = 2.0f;
  std::uint8_t kind = 0;   // 0 = fireball/flame, 1 = smoke plume, 2 = structural debris, 3 = collapse dust
  bool active = false;
};

struct WtcMegasimSummary {
  std::string scenario_name = "WTC 1 (North Tower) + AA Flight 11";
  std::string phase_label = "APPROACH";
  std::string outcome_label = "PROGRESSIVE COLLAPSE TO GRADE";
  WtcCollapseOutcome outcome = WtcCollapseOutcome::Survived;

  // Mass & geometry audit (NIST NCSTAR 1-1 / 1-2B)
  double tower_steel_mass_t = 0.0;
  double tower_total_mass_t = 0.0;
  double aircraft_mass_t = 0.0;
  double impact_ke_mj = 0.0;

  // Stage 1 Impact results
  int ext_cols_severed = 0;
  int core_cols_severed = 0;
  double impact_energy_steel_mj = 0.0;
  double impact_energy_slab_mj = 0.0;
  double impact_energy_exit_mj = 0.0;
  double max_engine_penetration_m = 0.0;
  bool engine_exited_tower = false;
  double impact_momentum_in_mns = 0.0;
  double impact_momentum_exit_mns = 0.0;

  // Stage 2 Post-Impact equilibrium (before fire)
  bool post_impact_stable = true;
  double post_impact_worst_dcr = 0.0;
  double post_impact_min_sf = 2.0;

  // Stage 3 Fire, thermal softening, creep & pull-in peaks
  double peak_truss_temp_c = 20.0;
  double peak_perim_temp_c = 20.0;
  double peak_core_temp_c = 20.0;
  double max_truss_sag_m = 0.0;
  double max_pull_in_kn = 0.0;
  double max_wall_bow_m = 0.0;

  // Stage 4 Emergent collapse / arrest metrics
  bool collapse_initiated = false;
  double collapse_init_time_min = -1.0;
  int collapse_init_floor_1idx = -1;
  int arrested_floor_1idx = -1;
  double collapse_duration_s = 0.0;
  double max_upper_tilt_deg = 0.0;
  double tilt_azimuth_deg = 0.0;  // 0=+Z South, +90=+X East, +-180=-Z North, -90=-X West
  double stage4_pe_released_gj = 0.0;
  double stage4_plastic_hinge_gj = 0.0;
  double stage4_accretion_gj = 0.0;

  // Current real-time playback state for live 3D HUD
  int current_visual_stage = 0;  // 0=Approach, 1=Impact, 2=Fire/Bowing, 3=Collapse/Final
  double playback_time_min = 0.0;
  double playback_impact_s = -0.35;
  double playback_collapse_s = 0.0;
  double live_upper_drop_m = 0.0;
  double live_upper_tilt_deg = 0.0;
  int live_crush_floor_1idx = 110;
  double live_peak_temp_c = 20.0;
  double live_cap_ratio = 2.5;
  double live_wall_bow_m = 0.0;
};

[[nodiscard]] WtcMegasimScenario parseWtcMegasimScenario(std::string_view name) noexcept;
[[nodiscard]] WtcMegasimConfig defaultConfigForWtcScenario(WtcMegasimScenario scenario) noexcept;

class WtcMegasim3DSolver {
 public:
  static constexpr int kMaxParticles = 760;

  explicit WtcMegasim3DSolver(const WtcMegasimConfig& cfg = defaultConfigForWtcScenario(WtcMegasimScenario::Wtc1NorthAA11));

  void reset(const WtcMegasimConfig& cfg);
  void setCutawayMode(bool cutaway) noexcept { cfg_.cutaway_mode = cutaway; }
  void setPlaybackSpeed(double speed) noexcept;
  void jumpToPhase(int phase_idx);  // 0=Approach/Impact, 1=Post-Impact, 2=Fire & Bowing, 3=Collapse/Final
  [[nodiscard]] WtcMegasimSummary step(double dt_real_s);

  // Full inspection accessors (used by tests & 3D scene bridge)
  [[nodiscard]] const WtcMegasimConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const WtcTowerBlueprint& blueprint() const noexcept { return bp_; }
  [[nodiscard]] const AircraftCatalogModel& aircraft() const noexcept { return ac_; }
  [[nodiscard]] const WtcMegasimSummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::vector<WtcHistorySample>& history() const noexcept { return history_; }
  [[nodiscard]] const WtcRenderSnapshot& liveRenderSnapshot() const noexcept { return live_snap_; }
  [[nodiscard]] const std::vector<WtcVisualParticle3D>& particles() const noexcept { return particles_; }

  // Exact per-member final / impact state accessors for millimeter-level verification
  [[nodiscard]] bool isPerimSevered(int fl, int col) const noexcept {
    return perim_severed_[static_cast<std::size_t>(fl) * kWtcPerimCols + static_cast<std::size_t>(col)] != 0;
  }
  [[nodiscard]] bool isCoreSevered(int fl, int col) const noexcept {
    return core_severed_[static_cast<std::size_t>(fl) * kWtcCoreCols + static_cast<std::size_t>(col)] != 0;
  }
  [[nodiscard]] float perimState(int fl, int col) const noexcept {
    return perim_state_[static_cast<std::size_t>(fl) * kWtcPerimCols + static_cast<std::size_t>(col)];
  }
  [[nodiscard]] float coreState(int fl, int col) const noexcept {
    return core_state_[static_cast<std::size_t>(fl) * kWtcCoreCols + static_cast<std::size_t>(col)];
  }

  // Exact 3D aircraft pose for live rendering during approach & impact penetration
  struct AircraftPose3D {
    float cx = 0.0f, cy = 350.0f, cz = -80.0f;
    float fx = 0.0f, fy = 0.0f, fz = 1.0f;  // forward unit vector
    float rx = 1.0f, ry = 0.0f, rz = 0.0f;  // right-wing unit vector
    float ux = 0.0f, uy = 1.0f, uz = 0.0f;  // up unit vector
    float intact_frac = 1.0f;               // 1.0 approaching -> 0.0 shredded inside tower
    bool visible = true;
  };
  [[nodiscard]] AircraftPose3D liveAircraftPose() const noexcept;

  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string plotJson() const;
  [[nodiscard]] std::string floorPlanJson() const;
  [[nodiscard]] std::string exportVtk3D() const;

 private:
  void runFullUnscriptedPhysics();
  void runStage1Impact();
  void runStage2And3ThermalStructural();
  void runStage4CollapseOrArrest();

  struct EquilibriumResult {
    bool stable = true;
    double max_active_dcr = 0.0;
    double sum_cap_n = 0.0;
    double weight_n = 0.0;
    double tilt_to_x = 0.0;
    double tilt_to_z = 0.0;
    double max_bow_m = 0.0;
  };
  EquilibriumResult solveStoryEquilibrium(int fl,
                                          std::array<double, kWtcPerimCols>& out_pp,
                                          std::array<double, kWtcCoreCols>& out_pc);
  void countMultiStoryUnbraced(int fl,
                               std::array<double, kWtcFloorSectors>& out_unb,
                               std::array<double, kWtcFloorSectors>& out_pull_sum) const;
  WtcRenderSnapshot captureSnapshot(double time_min,
                                    const std::vector<float>& gas_temp_c) const;
  void interpolateLiveSnapshot();
  void stepVisualParticles(double dt_real_s);
  void spawnParticle(float x, float y, float z, float vx, float vy, float vz,
                     float rad, float temp_norm, float max_age, std::uint8_t kind);
  float nextRand01() noexcept;

  WtcMegasimConfig cfg_{};
  WtcTowerBlueprint bp_{};
  AircraftCatalogModel ac_{};
  WtcMegasimSummary summary_{};

  // Exact aircraft 3D impact basis vectors & entry point
  std::array<double, 3> f_hat_{0.0, 0.0, 1.0};
  std::array<double, 3> r_hat_{1.0, 0.0, 0.0};
  std::array<double, 3> u_hat_{0.0, 1.0, 0.0};
  std::array<double, 3> p_impact_{0.0, 350.0, -kWtcHalfWidthM};

  // Full-tower millimeter state arrays (flattened [fl * N + idx])
  std::vector<float> perim_state_;
  std::vector<float> core_state_;
  std::vector<std::uint8_t> perim_severed_;
  std::vector<std::uint8_t> core_severed_;
  std::vector<std::uint8_t> perim_buckled_;
  std::vector<std::uint8_t> core_buckled_;

  std::vector<float> perim_sfrm_mm_;
  std::vector<float> core_sfrm_mm_;
  std::vector<float> truss_sfrm_mm_;
  std::vector<float> ceiling_intact_;
  std::vector<float> truss_damage_;
  std::vector<float> sector_fuel_kg_;
  std::vector<float> window_open_;

  std::vector<float> perim_temp_c_;
  std::vector<float> core_temp_c_;
  std::vector<float> perim_creep_;
  std::vector<float> core_creep_;
  std::vector<float> truss_bot_temp_c_;
  std::vector<float> truss_top_temp_c_;
  std::vector<float> truss_sag_m_;
  std::vector<float> truss_pull_kn_;
  std::vector<std::uint8_t> truss_seat_failed_;

  double tilt_dir_x_ = 0.0;
  double tilt_dir_z_ = 0.0;
  int impact_fl_lo_ = 80;
  int impact_fl_hi_ = 100;

  // Recorded unscripted history & Stage 4 collapse kinematics
  std::vector<WtcHistorySample> history_;
  std::vector<WtcRenderSnapshot> snapshots_;
  struct CollapseFrame {
    double t_s = 0.0;
    double drop_m = 0.0;
    double tilt_deg = 0.0;
    double v_down_m_s = 0.0;
    int crush_floor_1idx = 110;
  };
  std::vector<CollapseFrame> collapse_frames_;

  // Live visual playback cursor & particles
  double play_clock_s_ = 0.0;  // 0..2.2s Approach, 2.2..6.2s Slow-mo Impact, 6.2..20.2s Fire Timelapse, 20.2+ Collapse/Hold
  WtcRenderSnapshot live_snap_{};
  std::vector<WtcVisualParticle3D> particles_;
  int particle_cursor_ = 0;
  std::uint32_t rng_ = 0x911A2001u;
};

}  // namespace ms
