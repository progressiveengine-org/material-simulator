// SPDX-License-Identifier: AGPL-3.0-only
//
// Scene 147 (Tab #103): Real-Time 3D Paper Combustion, Scorching, Buckling & Tearing Lab
//
// Physics adapted to C++26 from nk412/burn (MIT License, Copyright 2026 Nagarjuna Kumarappan):
//   - 2D burn field (0.4 mm grid): thermal conduction, wind-leaned convective flame climb
//     (coarse plume grid), heterogeneous pyrolysis (fuel -> volatile gas + flame heat),
//     scorch softening ahead of fire, yellow-to-brown stain front, chamfer distance-to-sound
//     transform D, char crumble into holes, inward/outward thermal crack growth, and
//     adaptive burn speed-up as the remaining paper runs out.
//   - Position-Based Dynamics (PBD) deformable sheet (1.7 mm grid): drying-induced buckling
//     ahead of the fire, limpness under scorch, anisotropic thermal shrink & curl around
//     holes, stretch tearing & bridge breakage into detached 6-DOF burning flakes that keep
//     curling, smoldering, shedding embers/ash and crumble to pale ash.
//   - 7-wave divergence-free smoke wisps emitted from glowing char edges, ember/ash speck
//     transport with buoyancy/draught, and 8-block firelight telemetry.
#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class PaperBurnPreset : std::uint8_t {
  CoatedPhotoPrint = 0,  // Resin-coated 15.2 cm photo print, subtle natural curl, glossy melt -> matte char
  DryLetterSheet = 1,    // Matte uncoated A6 letter paper (fast lateral propagation, rapid brittle cracking)
  ThinTissueWisp = 2,    // Very thin translucent vellum/tissue sheet (rapid burn, wide char curl & flakes)
  WindFannedPhoto = 3,   // Same coated photo print with strong lateral draught & faster flame climb
};

/// Live 6-DOF burning torn-off paper flake detached from the main sheet.
struct PaperFlakePose {
  int id = 0;
  int vertex_offset = 0;
  int vertex_count = 0;
  int triangle_count = 0;
  int member_count = 0;
  float cx = 0.0f, cy = 0.0f, cz = 0.0f;
  float qx = 0.0f, qy = 0.0f, qz = 0.0f, qw = 1.0f;
  float ash = 0.0f;
  float age = 0.0f;
  float smoulder = 0.0f;
  bool alive = false;
};

/// Live ember or pale ash speck particle (points sprite with velocity streak).
struct PaperSpeck {
  float x = 0.0f, y = 0.0f, z = 0.0f;
  float vx = 0.0f, vy = 0.0f, vz = 0.0f;
  float r = 0.0f, g = 0.0f, b = 0.0f;
  float size_scale = 1.0f;
  float ember = 0.0f;
  bool alive = false;
};

/// Live smoke wisp row vertex (14 across x 100 rows x 8 wisps ribbon).
struct PaperWispSummary {
  int alive_wisps = 0;
  float max_height_cm = 0.0f;
  float warm_light_sum = 0.0f;
};

/// Firelight block telemetry (8 coarse blocks across the burning sheet).
struct PaperFireBlock {
  float x_cm = 0.0f;
  float y_cm = 0.0f;
  float power = 0.0f;  // cm^2/s burning rate
};

struct PaperBurnConfig {
  PaperBurnPreset preset = PaperBurnPreset::CoatedPhotoPrint;
  double half_width_cm = 7.60;      // 15.2 cm wide photo print (6 inch)
  double half_height_cm = 5.50;     // ~11 cm tall landscape print
  double wind_leven = 0.25;         // flame lean factor (0.05 .. 0.85)
  double pace_scale = 1.0;          // overall burn rate multiplier (0.2 .. 3.0)
  double ambient_draft_cm_s = 12.0; // lateral ember / ash drift [cm/s]
  double gravity_scale = 1.0;       // fraction of 980 cm/s^2 (display uses 300 -> 0.306)
  double gravity_cm_s2 = 300.0;     // gravity scale in cm/s^2 (v1 uses 300 cm/s^2 as in burn)
  bool wind_fan_enabled = false;
  bool day_mode = false;
  std::uint32_t seed = 412u;
};

struct PaperBurnSummary {
  double sim_time_s = 0.0;
  std::string preset_name;
  std::string phase_label;
  std::string outcome_label;

  double remaining_mass_pct = 100.0;    // 100*sum(F*C)/init
  double solid_area_pct = 100.0;        // 100*count(C>0.08)/init
  double charred_area_pct = 0.0;        // cells with F<0.45 & C>0.08
  double scorched_area_pct = 0.0;       // cells with S>0.2 & C>0.08
  double stained_area_pct = 0.0;        // cells with Y>0.15 & C>0.08
  double mean_heat_01 = 0.0;
  double max_heat_01 = 0.0;
  double peak_steel_equiv_c = 20.0;     // 20 + T*1000 C proxy

  double flaming_rate_cm2_s = 0.0;      // paper area turning to gas per sec
  double glowing_area_cm2 = 0.0;        // glowing char area
  int active_cracks = 0;
  int torn_flakes = 0;
  int active_flakes = 0;
  int active_embers = 0;
  int active_ash = 0;
  int active_wisps = 0;
  int sheet_links = 0;
  int broken_links = 0;
  int crumbled_cells = 0;

  float sheet_max_curl_cm = 0.0f;
  float sheet_max_disp_cm = 0.0f;
  float sheet_max_stretch = 1.0f;
  float self_shadow_min = 1.0f;
  float fire_block_power_sum = 0.0f;
  float fire_max_block_power = 0.0f;
  float smoke_max_height_cm = 0.0f;

  bool ignited = false;
  bool fully_burned = false;
  double burnout_time_s = -1.0;
  bool day_mode = false;
};

class PaperCombustion3DSolver {
 public:
  static constexpr double kCellCm = 0.04;
  static constexpr double kGone = 0.08;
  static constexpr double kHeatRange = 2.0;
  static constexpr double kDistRange = 1.6;
  static constexpr int kBlock = 4;
  static constexpr int kSheetSpacingDiv = 4;  // 1.72 mm PBD grid (spacing = 4 * kCellCm)

  explicit PaperCombustion3DSolver(const PaperBurnConfig& cfg = {});

  void configure(const PaperBurnConfig& cfg);
  void reset();
  PaperBurnSummary step(double dt_s);

  /// Ignite / hold flame near paper cm coordinate (x_cm, y_cm) for time-weighted heat pulse.
  void heatPaper(double x_cm, double y_cm, double radius_cm, double amount);
  /// Cut solid paper along a line segment (cm).
  void cutPaper(double xa, double ya, double xb, double yb);
  /// Erase rectangle of solid paper (cm).
  void erasePaper(double x_cm, double y_cm, double rx_cm, double ry_cm);
  /// Fan wind over region (multiplies cell burn speed).
  void fanPaper(double x_cm, double y_cm, double rx_cm, double ry_cm, double factor);
  /// Trigger interactive preset ignition (bottom center for photo, top center for tissue, etc.)
  void igniteDemo();

  [[nodiscard]] const PaperBurnConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const PaperBurnSummary& summary() const noexcept { return sum_; }

  [[nodiscard]] int burnNx() const noexcept { return nx_; }
  [[nodiscard]] int burnNy() const noexcept { return ny_; }
  [[nodiscard]] int plumeNx() const noexcept { return pw_; }
  [[nodiscard]] int plumeNy() const noexcept { return ph_; }
  [[nodiscard]] int sheetGx() const noexcept { return gx_; }
  [[nodiscard]] int sheetGy() const noexcept { return gy_; }
  [[nodiscard]] double halfWidthCm() const noexcept { return cfg_.half_width_cm; }
  [[nodiscard]] double halfHeightCm() const noexcept { return cfg_.half_height_cm; }

  // === Burn textures/fields (for GPU upload) ===
  [[nodiscard]] const std::vector<std::uint8_t>& burnPixelsRGBA() const noexcept { return burn_pixels_; }
  [[nodiscard]] const std::vector<std::uint8_t>& stainPixelsRGBA() const noexcept { return stain_pixels_; }
  [[nodiscard]] const std::vector<float>& gasGrid() const noexcept { return gas_grid_; }
  [[nodiscard]] const std::vector<float>& heatGrid() const noexcept { return T_; }
  [[nodiscard]] const std::vector<float>& fuelGrid() const noexcept { return F_; }
  [[nodiscard]] const std::vector<float>& solidGrid() const noexcept { return C_; }
  [[nodiscard]] const std::vector<float>& scorchGrid() const noexcept { return S_; }
  [[nodiscard]] const std::vector<float>& stainGrid() const noexcept { return Y_; }
  [[nodiscard]] const std::vector<float>& distGrid() const noexcept { return D_; }

  // === Deformable PBD sheet state ===
  [[nodiscard]] const std::vector<float>& sheetPosXYZW() const noexcept { return sh_pos_; }
  [[nodiscard]] const std::vector<std::uint8_t>& sheetPullByte() const noexcept { return sh_pull_bytes_; }
  [[nodiscard]] const std::vector<std::uint8_t>& sheetShadeByte() const noexcept { return sh_shade_bytes_; }
  [[nodiscard]] const std::vector<float>& sheetRestXYZ() const noexcept { return sh_rest_; }
  [[nodiscard]] const std::vector<float>& sheetNormalXYZ() const noexcept { return sh_normal_; }
  [[nodiscard]] const std::vector<float>& sheetChar() const noexcept { return sh_char_; }
  [[nodiscard]] const std::vector<float>& sheetHeat() const noexcept { return sh_heat_; }
  [[nodiscard]] const std::vector<float>& sheetSolid() const noexcept { return sh_solid_; }
  [[nodiscard]] const std::vector<std::uint8_t>& sheetMember() const noexcept { return sh_member_; }
  [[nodiscard]] const std::vector<std::uint8_t>& sheetBodyId() const noexcept { return sh_body_id_; }

  // === Torn flakes, specks, smoke wisps, firelight ===
  [[nodiscard]] const std::vector<PaperFlakePose>& flakes() const noexcept { return flakes_; }
  [[nodiscard]] const std::vector<float>& flakeLocalPosXYZW() const noexcept { return flake_local_pos_; }
  [[nodiscard]] const std::vector<float>& flakeLocalRestXYZ() const noexcept { return flake_local_rest_; }
  [[nodiscard]] const std::vector<float>& flakeLocalNormalXYZ() const noexcept { return flake_local_normal_; }
  [[nodiscard]] const std::vector<std::uint8_t>& flakeLocalChar() const noexcept { return flake_local_char_; }
  [[nodiscard]] const std::vector<std::uint8_t>& flakeLocalSolid() const noexcept { return flake_local_solid_; }
  [[nodiscard]] const std::vector<std::uint32_t>& flakeIndices() const noexcept { return flake_indices_; }
  [[nodiscard]] const std::vector<PaperSpeck>& specks() const noexcept { return specks_; }
  [[nodiscard]] const std::array<PaperFireBlock, 8>& fireBlocks() const noexcept { return fire_blocks_; }

  // Folded 3D smoke wisp mesh (WISPS x ROWS x ACROSS grid)
  static constexpr int kMaxWisps = 8;
  static constexpr int kWispAcross = 14;
  static constexpr int kWispRows = 96;
  [[nodiscard]] int wispVertCount() const noexcept { return kMaxWisps * kWispRows * kWispAcross; }
  [[nodiscard]] const std::vector<float>& wispPositionsXYZ() const noexcept { return wisp_pos_; }
  [[nodiscard]] const std::vector<float>& wispFacingXYZ() const noexcept { return wisp_facing_; }
  [[nodiscard]] const std::vector<float>& wispAlongXYZ() const noexcept { return wisp_along_; }
  [[nodiscard]] const std::vector<float>& wispLookRGBA() const noexcept { return wisp_look_; }

  /// 64x48 RGBA8 firelight map covering [-48, 48] x [-36, 36] cm wall plane.
  static constexpr int kLightMapW = 64;
  static constexpr int kLightMapH = 48;
  [[nodiscard]] const std::vector<std::uint8_t>& wallFirelightRGBA() const noexcept { return wall_light_rgba_; }
  [[nodiscard]] const std::vector<std::uint8_t>& sheetFirelightRGBA() const noexcept { return sheet_light_rgba_; }

  // 3D volumetric flame gas grid (coarse 16x24x12) directly from climb blocks + flame skin field
  static constexpr int kGasNx = 16;
  static constexpr int kGasNy = 24;
  static constexpr int kGasNz = 12;
  [[nodiscard]] const std::vector<float>& gas3DVolumeRGBA() const noexcept { return gas3d_rgba_; }
  [[nodiscard]] float firePowerTotal() const noexcept { return sum_.fire_block_power_sum; }

  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string plotJson() const;

 private:
  struct CrackTip {
    float i = 0.0f, j = 0.0f;
    float x = 0.0f, y = 0.0f;
    float left = 0.0f;
    bool active = false;
  };

  struct Spec {
    float x = 0.0f, y = 0.0f, z = 0.0f;
    float vx = 0.0f, vy = 0.0f, vz = 0.0f;
    float age = 0.0f, max_age = 0.0f;
    float size = 1.0f;
    float ember = 0.0f;
    bool pale = false;
    bool alive = false;
  };

  struct Wisp {
    bool alive = false;
    bool feeding = false;
    bool begun = false;
    float x = 0.0f, y = 0.0f;
    float along_x = 1.0f, along_y = 0.0f;
    float age = 0.0f, stop = 0.0f, owed = 0.0f, strength = 0.0f, most = 0.0f, left = 0.0f;
    int cell_k = 0;
  };

  struct FlakeBody {
    int id = 0;
    float px = 0.0f, py = 0.0f, pz = 0.0f;
    float vx = 0.0f, vy = 0.0f, vz = 0.0f;
    float qx = 0.0f, qy = 0.0f, qz = 0.0f, qw = 1.0f;
    float wx = 0.0f, wy = 0.0f, wz = 0.0f;
    float wind_x = 8.0f, wind_z = 0.0f;
    float fall = 22.0f;
    float die = 1.5f;
    float ash = 0.0f;
    float crumbling = 0.0f;
    float age = 1.2f;
    float smoulder = 2.0f;
    float bend = 0.0f;
    float bow = 0.0f;
    bool alive = false;
  };

  inline std::size_t idxB(int i, int j) const noexcept {
    return static_cast<std::size_t>(j) * static_cast<std::size_t>(w_) + static_cast<std::size_t>(i);
  }
  [[nodiscard]] int indexPaper(double x_cm, double y_cm) const noexcept;
  [[nodiscard]] double cellX(int i) const noexcept { return (static_cast<double>(i) - 0.5) * kCellCm - cfg_.half_width_cm; }
  [[nodiscard]] double cellY(int j) const noexcept { return (static_cast<double>(j) - 0.5) * kCellCm - cfg_.half_height_cm; }

  void initBurnField();
  void initSheet();
  void stepBurn(double dt_s, double ux, double uy);
  void climbGas(double dt, double ux, double uy);
  void substepBurn(double dt, double ux, double uy, bool last);
  void computeDistance();
  void growCracks();
  void writeBurnPixels(int x0, int x1, int y0, int y1);
  void buildGas3D();

  void stepSheet(double dt_s);
  void sheetSample();
  void sheetBuckle(double dt);
  void sheetTear();
  void sheetFindNormals();
  void sheetGather();
  void sheetFindTouching();
  void sheetSolveLinks();
  void sheetSolveCurl();
  void sheetSolveHold();
  void sheetSolveTouching();
  void sheetShade();
  void sheetUploadParticles();
  void sheetDetectPieces(bool allow_detach);
  void rebuildFlakeMeshes();

  void spawnSpeck(float x, float y, float z, bool ember);
  void stepSpecks(float dt, float studio = 1.0f);
  void stepWisps(float dt);
  void stepFlakes(float dt);
  void stepFirelight(float dt_s);
  void updateSummary();

  [[nodiscard]] float hashNoise2(double x, double y, std::uint32_t salt = 0u) const noexcept;
  [[nodiscard]] float rand01() noexcept;
  [[nodiscard]] float randSigned() noexcept;

  PaperBurnConfig cfg_{};
  PaperBurnSummary sum_{};

  // === Burn 2D grid (with 1-cell margin: w_ = nx_ + 2, h_ = ny_ + 2) ===
  int nx_ = 8, ny_ = 8, w_ = 10;
  int pw_ = 4, ph_ = 2;
  int x0_ = 1, x1_ = 0, y0_ = 1, y1_ = 0;  // active bounding box
  int bx0_ = 1, bx1_ = 0, by0_ = 1, by1_ = 0;
  bool lit_ = false;
  float flaming_ = 0.0f;
  float glowing_ = 0.0f;
  float clock_ = 0.0f;
  float burn_rate_ = 1.0f, wanted_rate_ = 1.0f;
  int looked_ = 0;
  int unmeasured_ = 0;
  int crumbled_cells_ = 0;
  int init_cells_ = 1;
  float rate_multiplier_ = 1.0f;
  float bias_ux_ = 0.0f;

  std::vector<float> T_, next_T_, F_, C_, S_, Y_, speed_, D_, next_D_, limit_;
  std::vector<float> gas_, rising_, plume_, licking_, soot_;
  std::vector<std::uint8_t> burn_pixels_, stain_pixels_;
  std::vector<float> gas_grid_;
  std::vector<std::uint8_t> gas3d_rgba_;
  std::vector<CrackTip> crack_tips_;

  // === PBD sheet ===
  int gx_ = 16, gy_ = 16, n_sheet_ = 256;
  float dx_sh_ = 0.17f, dy_sh_ = 0.17f;
  int n_links_ = 0;
  std::vector<std::uint16_t> sh_a_, sh_b_;
  std::vector<std::uint8_t> sh_structural_, sh_whole_;
  std::vector<float> sh_length_;
  std::vector<int> sh_right_, sh_up_, sh_rise_, sh_fall_;

  std::vector<float> sh_pos_, sh_old_, sh_rest_, sh_work_, sh_normal_;
  std::vector<float> sh_shape_, sh_char_, sh_heat_, sh_solid_, sh_soft_, sh_curl_;
  std::vector<float> sh_away_x_, sh_away_y_, sh_temper_, sh_warmth_, sh_dry_, sh_ripple_;
  std::vector<std::uint8_t> sh_member_, sh_solid_member_, sh_cells_valid_, sh_body_id_, sh_pull_bytes_, sh_shade_bytes_;
  std::vector<int> sh_cell_idx_;
  std::vector<int> sh_nearby_;
  std::vector<std::uint8_t> sh_whole_cur_;
  std::vector<int> sh_link_cur_;

  float sheet_time_ = 0.0f;
  float sheet_motion_ = 0.0f;
  float sheet_undried_ = 0.0f;
  bool sheet_dries_ = false;
  std::vector<float> sh_shade_acc_;
  int sh_shade_cursor_ = 0;

  // === Flakes ===
  std::vector<FlakeBody> flakes_;
  std::map<int, int> body_to_flake_slot_;
  int next_flake_id_ = 1;
  std::vector<PaperFlakePose> flake_poses_;
  std::vector<float> flake_local_pos_, flake_local_rest_, flake_local_normal_;
  std::vector<std::uint8_t> flake_local_char_, flake_local_solid_;
  std::vector<std::uint32_t> flake_indices_;

  // === Specks / embers / ash ===
  static constexpr int kMaxSpecks = 700;
  std::vector<Spec> specs_;
  int speck_cursor_ = 0;
  std::vector<PaperSpeck> specks_;

  // === Folded smoke wisps ===
  std::array<Wisp, kMaxWisps> wisps_{};
  std::vector<float> wisp_pos_, wisp_facing_, wisp_along_, wisp_look_;
  float wisp_time_ = 0.0f;
  int wisp_living_ = 0;

  // === Firelight ===
  std::array<PaperFireBlock, 8> fire_blocks_{};
  std::array<float, 8> fire_x_acc_{}, fire_y_acc_{}, fire_p_acc_{};
  std::vector<std::uint8_t> wall_light_rgba_, sheet_light_rgba_;
  float fire_power_smooth_ = 0.0f;

  // === History for diagnostic plot ===
  std::array<std::uint32_t, 2> pad_unused_{};
  int piece_tick_ = 0;
  struct HistPt {
    float t = 0.0f;
    float heat = 0.0f;
    float flame = 0.0f;
    float disp = 0.0f;
  };
  std::vector<HistPt> history_;
  float hist_timer_ = 0.0f;

  std::uint32_t rng_ = 0x412B00E5u;
};

}  // namespace ms
