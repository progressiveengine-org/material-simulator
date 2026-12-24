// SPDX-License-Identifier: AGPL-3.0-only
// Material Simulator 7.0 — Track 14: DriveSim-Compatible 3D World & Map Editor Bridge
// Faithfully implements `drivesim-org/driving-simulator.cpp` semantic patch semantics
// (`*.fspatch.json`, layers: roads/buildings/bridges/terrain/objects/trees, undo/redo)
// coupled directly to live Material Simulator 7.0 structural/asphalt/bridge destruction!
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class MapEntityKind : std::uint8_t {
  RoadSegment = 0,
  BridgeSpan = 1,
  BuildingBlock = 2,
  TerrainTile = 3,
  TreeProp = 4,
  TrafficObject = 5,
};

struct MapEntity3D {
  int id = 0;
  MapEntityKind kind = MapEntityKind::RoadSegment;
  std::string layer = "roads";
  std::string material = "Asphalt WLF";
  double x = 0.0, y = 0.0, z = 0.0;
  double sx = 2.0, sy = 0.2, sz = 1.2;
  double integrity_01 = 1.0;
  double damage_01 = 0.0;
  bool destroyed = false;
  bool hidden = false;
};

struct FsPatchOp {
  std::string op;      // "add", "delete", "set_material", "detonate"
  int entity_id = 0;
  MapEntityKind kind = MapEntityKind::RoadSegment;
  std::string material;
  double x = 0.0, y = 0.0, z = 0.0;
};

struct DriveSimMapSummary {
  int total_entities = 0;
  int visible_entities = 0;
  int destroyed_entities = 0;
  int patch_ops_applied = 0;
  int undo_depth = 0;
  int redo_depth = 0;
  double mean_integrity_pct = 100.0;
  bool destruction_active = false;
  std::string map_name = "DriveSim Highway & River Crossing";
  std::string status = "EDITOR READY (FSPATCH V1)";
};

class DriveSimMapEditorBridge {
 public:
  DriveSimMapEditorBridge();

  void loadDefaultWorld();
  int addEntity(MapEntityKind kind, double x, double z, std::string_view material = "Concrete C40");
  bool deleteEntity(int id);
  bool setEntityMaterial(int id, std::string_view material);
  bool undo();
  bool redo();

  /// Triggers coupled Material Simulator destruction (blast / flood / convoy overload) on the map!
  void triggerMapDestruction(double blast_x, double blast_z, double blast_radius_m);
  DriveSimMapSummary step(double dt_s);

  /// Exports exact DriveSim-compatible `*.fspatch.json` semantic patch log.
  [[nodiscard]] std::string exportFsPatchJson() const;
  /// Replays a simplified `*.fspatch.json` operation log deterministically.
  bool importFsPatchJson(std::string_view patch_json);

  [[nodiscard]] const DriveSimMapSummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::vector<MapEntity3D>& entities() const noexcept { return entities_; }
  [[nodiscard]] std::string statusJson() const;

 private:
  void rebuildFromOps();
  void refreshSummary();

  std::vector<MapEntity3D> base_entities_;
  std::vector<MapEntity3D> entities_;
  std::vector<FsPatchOp> undo_stack_;
  std::vector<FsPatchOp> redo_stack_;
  DriveSimMapSummary summary_{};
  int next_id_ = 100;
  double sim_time_s_ = 0.0;
  bool destruction_active_ = false;
};

}  // namespace ms
