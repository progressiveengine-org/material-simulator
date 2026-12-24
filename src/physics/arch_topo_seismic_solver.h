// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class ArchTopoSeismicMode : std::uint8_t {
  TopologyOpt3DSimp = 0,     // Genuine 3D SIMP sensitivity-filtered density topology optimizer + ASCII STL export
  PileSoilLiquefaction = 1,  // Eurocode 7 layered soil pile bearing + Seed-Idriss seismic liquefaction & settlement
  SeismicPancakeCollapse = 2,// 6-story RC building under El Centro / Kobe accelerogram with pancake floor collapse
};

struct TopoVoxel3D {
  int ix = 0, iy = 0, iz = 0;
  double x = 0.0, y = 0.0, z = 0.0;
  double density = 0.5;       // SIMP material density rho in [0.02 .. 1.0]
  double strain_energy = 0.0; // Local compliance sensitivity
};

struct SeismicFloorSlab3D {
  int story = 0;
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0;
  double tilt_rad = 0.0;
  double drift_ratio = 0.0;   // Inter-story drift ratio (> 0.025 => column hinge failure)
  bool collapsed = false;
};

struct ArchTopoSeismicConfig {
  ArchTopoSeismicMode mode = ArchTopoSeismicMode::TopologyOpt3DSimp;
  // 3D SIMP Topology Optimization
  double target_vol_frac = 0.42;  // Target retained mass fraction [0.20..0.75]
  double load_kn = 65.0;          // Tip/midspan design load [kN]
  int topo_preset = 0;            // 0 = Cantilever Balcony Bracket, 1 = Arch Bridge Truss
  // Eurocode 7 Pile & Liquefaction
  double pile_length_m = 14.0;
  double pile_diameter_m = 0.60;
  double water_table_depth_m = 2.5;
  // Seismic Accelerogram
  double seismic_pga_g = 0.45;    // Peak Ground Acceleration [g] (El Centro = 0.35g, Kobe = 0.82g)
  int quake_record = 0;           // 0 = El Centro 1940, 1 = Kobe 1995
};

struct ArchTopoSeismicSummary {
  double sim_time_s = 0.0;
  // Topology Optimization
  int topo_solid_voxels = 0;
  int topo_total_voxels = 0;
  double achieved_vol_frac = 0.0;
  double compliance_reduction_pct = 0.0;
  double stiffness_to_mass_gain = 1.0;
  // Pile & Liquefaction
  double pile_capacity_kn = 0.0;
  double pile_settlement_mm = 0.0;
  double liquefaction_fs = 2.0;    // Seed-Idriss FS_L (< 1.0 => soil liquefies!)
  bool soil_liquefied = false;
  // Seismic Pancake Collapse
  double ground_accel_g = 0.0;
  double max_drift_pct = 0.0;
  int collapsed_stories = 0;
  int total_stories = 6;
  bool pancake_collapse = false;
};

[[nodiscard]] ArchTopoSeismicMode parseArchTopoSeismicMode(std::string_view name) noexcept;

/// Architecture & Civil Engineering Studio 2.0:
///   - True 3D SIMP Topology Optimization (optimality-criteria density carving + direct `.STL` export)
///   - Eurocode 7 Layered Soil Pile Foundation & Seed-Idriss Seismic Liquefaction Evaluator
///   - 6-Story Reinforced Concrete Seismic Accelerogram & Progressive Pancake Collapse Simulator
class ArchTopoSeismicSolver {
 public:
  explicit ArchTopoSeismicSolver(const ArchTopoSeismicConfig& cfg = {});

  void configure(const ArchTopoSeismicConfig& cfg);
  void reset();
  [[nodiscard]] ArchTopoSeismicSummary step(double dt_s);

  /// Exports all solid voxels (`density >= 0.48`) from the 3D SIMP Topology Optimizer as ASCII `.STL`.
  [[nodiscard]] std::string exportTopologyStl() const;

  [[nodiscard]] const ArchTopoSeismicConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<TopoVoxel3D>& topoVoxels() const noexcept { return topo_; }
  [[nodiscard]] int topoNx() const noexcept { return topo_nx_; }
  [[nodiscard]] int topoNy() const noexcept { return topo_ny_; }
  [[nodiscard]] int topoNz() const noexcept { return topo_nz_; }
  [[nodiscard]] const std::vector<SeismicFloorSlab3D>& slabs() const noexcept { return slabs_; }
  [[nodiscard]] const ArchTopoSeismicSummary& lastSummary() const noexcept { return summary_; }

 private:
  void runSimpIteration();
  void evaluatePileSoil();
  void stepSeismicCollapse(double dt_s);

  ArchTopoSeismicConfig cfg_;
  double time_s_ = 0.0;
  int topo_nx_ = 14;
  int topo_ny_ = 6;
  int topo_nz_ = 4;
  double initial_compliance_ = 1.0;
  std::vector<TopoVoxel3D> topo_;
  std::vector<SeismicFloorSlab3D> slabs_;
  ArchTopoSeismicSummary summary_{};
};

}  // namespace ms
