// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class DestructionToolKind : std::uint8_t {
  BlastChargeC4 = 0,
  Cannon120mmApfsds = 1,
  HydraulicPress500t = 2,
  TsunamiDamRelease = 3,
  WreckingBallSteel = 4,
};

enum class ArenaActorKind : std::uint8_t {
  TemperedGlassShard = 0,
  BrickMasonryBlock = 1,
  TimberIzbaLog = 2,
  SteelIBeam = 3,
  XpbdRubberNode = 4,
  SphWaterParticle = 5,
  DestructorImpactor = 6,
};

struct ArenaBody3D {
  int id = 0;
  ArenaActorKind kind = ArenaActorKind::BrickMasonryBlock;
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double sx = 0.25, sy = 0.14, sz = 0.14;
  double mass_kg = 4.0;
  double stress_mpa = 0.0;
  double fracture_strength_mpa = 15.0;
  double damage = 0.0;
  double splash_impulse_ns = 0.0;
  bool fractured = false;
  bool bonded = true;
};

struct UnifiedDestructionConfig {
  DestructionToolKind tool = DestructionToolKind::BlastChargeC4;
  double tool_power = 1.0;        // Normalized power [0.2 .. 3.0]
  double blast_tnt_kg = 2.5;
  double cannon_vel_m_s = 1450.0;
  bool enable_water_tank = true;
  bool enable_glass_wall = true;
  bool enable_brick_timber = true;
  bool enable_xpbd_rubber = true;
};

struct UnifiedDestructionSummary {
  double sim_time_s = 0.0;
  int total_actors = 0;
  int fractured_glass_shards = 0;
  int displaced_masonry_blocks = 0;
  int sph_water_particles = 0;
  int two_way_fluid_solid_contacts = 0;
  double peak_blast_kpa = 0.0;
  double peak_kinetic_energy_kj = 0.0;
  double water_splash_height_m = 0.0;
  double modal_audio_hz = 0.0;
  double fracture_impulse_01 = 0.0;
  std::string status = "READY";
};

[[nodiscard]] DestructionToolKind parseDestructionTool(std::string_view name) noexcept;

/// True 2-Way Coupled 3D Destruction Sandbox ("Everything Breaks Everything"):
/// Co-simulates Voronoi-shattering tempered glass, bonded masonry & timber walls, structural steel beams,
/// XPBD soft rubber sphere, and 3D SPH water tank interacting simultaneously with blast waves, cannon shells,
/// a 500t press ram, and wrecking balls.
class UnifiedDestructionSandbox3DSolver {
 public:
  explicit UnifiedDestructionSandbox3DSolver(const UnifiedDestructionConfig& cfg = {});

  void reset();
  void triggerTool(DestructionToolKind tool, double power = 1.0);
  int spawnActor(ArenaActorKind kind, double x, double y, double z);
  [[nodiscard]] UnifiedDestructionSummary step(double dt_s);
  [[nodiscard]] std::string statusJson() const;

  [[nodiscard]] const UnifiedDestructionConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<ArenaBody3D>& actors() const noexcept { return actors_; }
  [[nodiscard]] const UnifiedDestructionSummary& summary() const noexcept { return summary_; }

 private:
  UnifiedDestructionConfig cfg_{};
  std::vector<ArenaBody3D> actors_;
  double time_s_ = 0.0;
  bool tool_fired_ = false;
  int next_id_ = 1;
  UnifiedDestructionSummary summary_{};
};

}  // namespace ms
