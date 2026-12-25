// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

/// Armor preset packages for the Deep 3D Microsecond Armor Penetration Lab (Scene 97).
enum class DeepArmorPreset : std::uint8_t {
  ModernMbtChobhamEra = 0,   // Kontakt-5 ERA + Air + HHA + SiC Ceramic + NERA + RHA + Kevlar Spall Liner
  RenaultFt17Riveted = 1,    // Authentic 1918 16 mm riveted Krupp steel + angle-iron frame + 18 poppable rivets
  MonolithicRhaThick = 2,    // Classic 180 mm rolled homogeneous armor (hydrodynamic cavity + shear plug benchmark)
  BodyArmorNij4Ceramic = 3,  // NIJ IV 12 mm B4C ceramic + 18 mm UHMWPE Dyneema + ballistic gelatin BFS block
};

/// Anti-armor projectile classes simulated with microsecond eroding/hydrodynamic/spall physics.
enum class DeepProjectileKind : std::uint8_t {
  Apfsds120Dm53 = 0,   // 120 mm DM53/M829A4 DU/WHA long-rod penetrator (L=640 mm, v=1750 m/s, Tate erosion)
  Heat105Shaped = 1,   // 105/125 mm shaped-charge copper jet (v_tip=8400 m/s, Birkhoff-Tate + ERA disruption)
  Aphe37Pak36 = 2,     // 37 mm Pak 36 APHE (0.685 kg @ 760 m/s, post-penetration bursting charge!)
  Apcbc75Kwk40 = 3,    // 75 mm KwK 40 APCBC (6.8 kg @ 750 m/s, ballistic cap normalization + heavy plug)
  HeFrag125Hesh = 4,   // 125 mm HE-FRAG / HESH (24 GPa outer blast -> Hopkinson rear-face scabbing spall!)
  Rifle762M993Ap = 5,  // 7.62x51 mm M993 WC-core AP (8.2 g @ 930 m/s, ~18 mm RHA -> NIJ IV dwell & FT-17 test!)
};

/// Material class for each individual layer in the multi-layer armor stack.
enum class DeepArmorLayerMat : std::uint8_t {
  RhaSteel = 0,
  HhaSteel = 1,
  SicCeramic = 2,
  B4cCeramic = 3,
  NeraSandwich = 4,
  EraExplosive = 5,
  UhmwpeDyneema = 6,
  KevlarSpallLiner = 7,
  BallisticClay = 8,
  AirGap = 9,
};

/// Axial slice station along a single armor layer's thickness (for 3D carved cutaway bore mesh).
struct DeepArmorSliceStation {
  double u_local_m = 0.0;     // Depth along layer thickness from u0 [m]
  double center_v_m = 0.0;    // Bore centerline offset along plate face height [m]
  double radius_m = 0.0;      // Carved cavity radius [m] (0 = intact solid)
  double wall_temp_k = 293.0; // Sheared tunnel wall temperature [K]
  double stress_01 = 0.0;     // Instantaneous elastic-plastic shock / von Mises intensity [0..1]
  double damage_01 = 0.0;     // Cumulative damage / comminution / plastic strain [0..1]
};

/// Live state of a single armor layer inside the tilted cross-section stack.
struct DeepArmorLayerState {
  DeepArmorLayerMat material = DeepArmorLayerMat::RhaSteel;
  double u0_m = 0.0;               // Start thickness coordinate along plate normal [m]
  double thickness_m = 0.05;       // Layer thickness [m]
  double rho_kg_m3 = 7850.0;
  double yield_gpa = 0.95;
  double r_t_gpa = 4.20;           // Dynamic Tate cavity resistance [GPa]
  double c_sound_m_s = 5920.0;
  double melt_temp_k = 1780.0;
  double rha_eff_ke = 1.0;
  double rha_eff_ce = 1.0;
  double entry_lip_m = 0.0;        // Rolled-back front crater petal height [m]
  double exit_bulge_m = 0.0;       // Back-face plastic dome / exit petaling / BFS [m]
  double ceramic_cone_r_m = 0.0;   // Expanding 65 deg Hertzian fracture cone radius in SiC/B4C [m]
  double nera_bulge_m = 0.0;       // Lateral elastomer-driven steel bulge in NERA [m]
  double max_damage_01 = 0.0;
  double peak_temp_k = 293.0;
  bool perforated = false;
  bool era_detonated = false;
  double era_det_time_us = -1.0;
  std::vector<DeepArmorSliceStation> slices;
};

/// Individual 3D structural rivet on the Renault FT-17 riveted armor plate.
struct DeepArmorRivet3D {
  double v_local_m = 0.0;  // Vertical position on plate
  double w_local_m = 0.0;  // Depth position along cutaway half (<= 0) or front half (> 0)
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double wx = 0.0, wy = 0.0, wz = 0.0;
  bool sheared = false;
  bool hit_witness = false;
};

/// Rigid 3D tumbling fragment / shear plug / ERA flyer plate / ceramic shard / spall splinter.
struct DeepPenetrationDebris3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double wx = 0.0, wy = 0.0, wz = 0.0;
  double sx = 0.012, sy = 0.012, sz = 0.012;
  double mass_kg = 0.01;
  double temp_k = 900.0;
  std::uint32_t color_hex = 0xf97316u;
  int kind = 0;  // 0=spall_steel, 1=ceramic_shard, 2=era_flyer_plate, 3=shear_plug, 4=aphe_frag, 5=front_ejecta
  bool active = false;
  bool hit_witness = false;
};

/// Incandescent spark / molten plasma droplet particle.
struct DeepPenetrationSpark3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double temp_k = 1800.0;
  double age_us = 0.0;
  double life_us = 120.0;
  bool active = false;
};

/// Impact dent mark recorded on the rear steel ballistic witness plate!
struct WitnessImpactMark3D {
  double y = 0.0;
  double z = 0.0;
  double radius_m = 0.010;
  double heat_01 = 1.0;
  int kind = 0;  // 0=spall, 1=rivet, 2=plug_or_rod, 3=aphe_frag
};

struct DeepArmorPenetrationConfig {
  DeepArmorPreset armor = DeepArmorPreset::ModernMbtChobhamEra;
  DeepProjectileKind projectile = DeepProjectileKind::Apfsds120Dm53;
  double obliquity_deg = 25.0;        // [0 .. 68 deg] plate slope angle around Z axis
  double velocity_scale = 1.0;        // [0.5 .. 1.5] impact velocity multiplier
  double time_scale_us_per_s = 140.0; // Slow-motion replay rate [30 .. 600 us per real second]
  bool cutaway_mode = true;           // true=3D z<=0 cutaway cross-section, false=Full 360 deg plate
};

struct DeepArmorPenetrationSummary {
  double sim_time_us = 0.0;
  double impact_vel_m_s = 1750.0;
  double current_vel_m_s = 1750.0;
  double residual_vel_m_s = 0.0;
  double penetration_vel_u_m_s = 0.0;
  double proj_len_initial_mm = 640.0;
  double proj_len_current_mm = 640.0;
  double proj_diam_mm = 24.0;
  double proj_tip_x_m = -0.58;
  double proj_tip_y_m = 0.0;
  double proj_dir_x = 1.0;
  double proj_dir_y = 0.0;
  double penetrated_depth_mm = 0.0;
  double total_stack_thickness_mm = 0.0;
  double total_rha_equiv_mm = 0.0;
  double predicted_rha_pen_mm = 0.0;
  double peak_pressure_gpa = 0.0;
  double peak_temp_k = 293.0;
  double ceramic_dwell_us = 0.0;
  double backface_bfs_mm = 0.0;
  double shock_front_u_m = 0.0;
  double release_wave_u_m = 0.0;
  double flash_intensity_01 = 0.0;
  double aphe_flash_01 = 0.0;
  double aphe_burst_x_m = 0.0;
  double aphe_burst_y_m = 0.0;
  double witness_x_m = 0.78;
  int sheared_rivets = 0;
  int spall_fragments = 0;
  int witness_hits = 0;
  bool fired = false;
  bool impacted = false;
  bool perforated = false;
  bool ricocheted = false;
  bool stopped = false;
  bool era_detonated = false;
  bool aphe_detonated = false;
  bool hesh_spall_triggered = false;
  std::string outcome = "ARMED";
};

[[nodiscard]] DeepArmorPreset parseDeepArmorPreset(std::string_view name) noexcept;
[[nodiscard]] DeepProjectileKind parseDeepProjectileKind(std::string_view name) noexcept;
[[nodiscard]] const char* deepArmorPresetName(DeepArmorPreset preset) noexcept;
[[nodiscard]] const char* deepProjectileName(DeepProjectileKind proj) noexcept;
[[nodiscard]] const char* deepArmorLayerMatName(DeepArmorLayerMat mat) noexcept;

/// Material Simulator 15.0 (Scene 97): Deep 3D Microsecond Armor Penetration & Composite Cutaway Solver.
/// Integrates Alekseevskii-Tate eroding long-rod & shaped-charge jet ODEs, ceramic Lundberg interface dwell
/// & 65 deg Hertzian fracture cone, Kontakt-5 ERA flyer-plate lateral shear disruption, NERA plate bulging,
/// oblique ricochet & normalization, Renault FT-17 sheared flying rivets, APHE post-penetration burst,
/// HESH/HE Hopkinson rear-face scabbing, and Newtonian 3D spall cone impacts on a rear witness plate.
class DeepArmorPenetration3DSolver {
 public:
  explicit DeepArmorPenetration3DSolver(const DeepArmorPenetrationConfig& cfg = {});

  void configure(const DeepArmorPenetrationConfig& cfg);
  void setLiveParams(double obliquity_deg, double velocity_scale, double time_scale_us_per_s, bool cutaway_mode);
  void armIntact();
  void fire();
  [[nodiscard]] DeepArmorPenetrationSummary step(double dt_us);

  // Analytical V&V terminal ballistics reference laws
  [[nodiscard]] static double analyticalTateHydrodynamicVelocity(
      double v_m_s, double rho_p, double rho_t, double y_p_pa, double r_t_pa) noexcept;
  [[nodiscard]] static double analyticalLanzOdermattMm(
      double l_rod_mm, double d_rod_mm, double rho_p, double v_m_s, double obliquity_deg, double bhn_t = 300.0) noexcept;
  [[nodiscard]] static double analyticalBirkhoffJetVelocity(
      double v_collapse_m_s, double half_angle_deg) noexcept;
  [[nodiscard]] static double analyticalHopkinsonSpallThicknessMm(
      double pulse_len_mm, double sigma_spall_gpa, double sigma_peak_gpa) noexcept;
  [[nodiscard]] static double analyticalRechtIpsonResidualMs(
      double v_imp_m_s, double v_bl_m_s, double mass_ratio_a = 0.88) noexcept;

  // Coordinate conversions between world (x, y, z) and tilted plate-local (u, v, w)
  void worldToPlateLocal(double x, double y, double z, double& u, double& v, double& w) const noexcept;
  void plateLocalToWorld(double u, double v, double w, double& x, double& y, double& z) const noexcept;

  [[nodiscard]] const DeepArmorPenetrationConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const DeepArmorPenetrationSummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::vector<DeepArmorLayerState>& layers() const noexcept { return layers_; }
  [[nodiscard]] const std::vector<DeepArmorRivet3D>& rivets() const noexcept { return rivets_; }
  [[nodiscard]] const std::vector<DeepPenetrationDebris3D>& debris() const noexcept { return debris_; }
  [[nodiscard]] const std::vector<DeepPenetrationSpark3D>& sparks() const noexcept { return sparks_; }
  [[nodiscard]] const std::vector<WitnessImpactMark3D>& witnessMarks() const noexcept { return witness_marks_; }
  [[nodiscard]] double plateHalfHeightM() const noexcept { return 0.34; }
  [[nodiscard]] double plateHalfDepthM() const noexcept { return 0.32; }
  [[nodiscard]] std::string statusJson() const;

 private:
  void initArmorStack();
  void initProjectileProps();
  void initRivets();
  void substepMicro(double dt_us);
  void updateShockWaves(double dt_us);
  void updateDebrisAndSparks(double dt_us);
  void carveBoreAt(double u_m, double v_m, double radius_m, double temp_k, double damage_inc);
  void spawnSpallCone(double x, double y, double z, double base_speed, int count, int kind, double temp_k, double cone_half_rad);
  void spawnFrontEjecta(double x, double y, double z, double speed, int count, int kind, double temp_k);
  void spawnSparks(double x, double y, double z, double dir_x, double dir_y, double speed, int count, double temp_k);
  void triggerEraDetonation(DeepArmorLayerState& layer);
  void triggerHeshHopkinsonSpall();
  void triggerApheInternalBurst();
  void shearNearbyRivets(double impulse_gpa);
  void recordWitnessMark(double y, double z, double radius_m, int kind);
  double nextRand() noexcept;

  DeepArmorPenetrationConfig cfg_{};
  DeepArmorPenetrationSummary summary_{};
  std::vector<DeepArmorLayerState> layers_;
  std::vector<DeepArmorRivet3D> rivets_;
  std::vector<DeepPenetrationDebris3D> debris_;
  std::vector<DeepPenetrationSpark3D> sparks_;
  std::vector<WitnessImpactMark3D> witness_marks_;

  double cos_ob_ = 1.0;
  double sin_ob_ = 0.0;
  double time_us_ = 0.0;
  double impact_time_us_ = -1.0;
  double exit_time_us_ = -1.0;
  double proj_rho_ = 18600.0;
  double proj_yp_pa_ = 1.6e9;
  double proj_mass_kg_ = 4.6;
  double proj_len_0_m_ = 0.64;
  double proj_len_m_ = 0.64;
  double proj_diam_m_ = 0.024;
  double proj_v0_m_s_ = 1750.0;
  double proj_v_m_s_ = 1750.0;
  double proj_x_m_ = -0.56;
  double proj_y_m_ = 0.0;
  double proj_dir_x_ = 1.0;
  double proj_dir_y_ = 0.0;
  double jet_coherence_ = 1.0;     // Reduced by ERA flyer plate & NERA lateral bulging
  double dwell_rem_us_ = 0.0;
  double stack_end_u_m_ = 0.35;
  double max_u_reached_m_ = 0.0;
  bool is_eroding_rod_ = true;
  bool is_shaped_charge_ = false;
  bool is_he_hesh_ = false;
  bool has_aphe_fuze_ = false;
  bool shear_plug_ejected_ = false;
  bool back_spall_emitted_ = false;
  double last_spark_us_ = -100.0;
  std::uint32_t rng_ = 0x97a4f31du;
};

}  // namespace ms
