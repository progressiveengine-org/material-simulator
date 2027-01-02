// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/paper_combustion_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <queue>

namespace ms {

namespace {

// Physical constants matching nk412/burn (cm / s / C-equivalent heat)
constexpr double kConduct = 0.028;
constexpr double kPlume = 1.5;
constexpr double kSootRate = 0.42;
constexpr double kPyrolysis = 4.2;
constexpr double kFlameHeat = 1.75;
constexpr double kCrumble = 6.0;
constexpr double kCrackLag = 0.12;
constexpr double kGlowHeat = 1.1;
constexpr double kCooling = 0.62;
constexpr double kPace = 0.45;
constexpr double kHurry = 3.0;
constexpr double kHurryFrom = 0.5;
constexpr int kLookEvery = 15;
constexpr double kMaxStep = 0.0076;

constexpr double kShrink = 0.07;
constexpr double kDrag = 2.0e-6;
constexpr double kSoftReach = 0.7;
constexpr double kTearStretch = 1.35;
constexpr double kCurlBase = 5.2;
constexpr double kBuckleH = 0.62;
constexpr double kTopApart = 0.15;
constexpr int kBaside = 3;
constexpr int kPbdIters = 7;
constexpr double kCurlRadius = 56.0;

constexpr float kMaxPlume = 3.2f;
constexpr double kWispEvery = 0.025;
constexpr double kWispWidth = 1.1;
constexpr float kWispFade = 0.3f;

inline double clampD(double v, double lo, double hi) noexcept {
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

inline float clampF(float v, float lo, float hi) noexcept {
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

inline float smoothstepF(float e0, float e1, float x) noexcept {
  const float t = clampF((x - e0) / std::max(1e-6f, e1 - e0), 0.0f, 1.0f);
  return t * t * (3.0f - 2.0f * t);
}

// Smooth 2D value noise for heterogeneous paper burn speed & natural sheet waviness.
float valueNoise2(double x, double y, std::uint32_t seed) noexcept {
  const double fx = std::floor(x);
  const double fy = std::floor(y);
  const int ix = static_cast<int>(fx);
  const int iy = static_cast<int>(fy);
  const double tx = x - fx;
  const double ty = y - fy;
  const double u = tx * tx * (3.0 - 2.0 * tx);
  const double v = ty * ty * (3.0 - 2.0 * ty);
  auto h = [seed](int a, int b) noexcept -> float {
    std::uint32_t s = static_cast<std::uint32_t>(a) * 374761393u +
                      static_cast<std::uint32_t>(b) * 668265263u + seed * 1442695041u;
    s = (s ^ (s >> 13u)) * 1274126177u;
    s ^= (s >> 16u);
    return static_cast<float>((s & 0xFFFFu) / 65535.0) * 2.0f - 1.0f;
  };
  const float n00 = h(ix, iy), n10 = h(ix + 1, iy);
  const float n01 = h(ix, iy + 1), n11 = h(ix + 1, iy + 1);
  const float nx0 = n00 + static_cast<float>(u) * (n10 - n00);
  const float nx1 = n01 + static_cast<float>(u) * (n11 - n01);
  return nx0 + static_cast<float>(v) * (nx1 - nx0);
}

struct Quat {
  float x = 0, y = 0, z = 0, w = 1;
};
Quat quatMul(const Quat& a, const Quat& b) noexcept {
  return {
      a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
      a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
      a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
      a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
}
void quatNormalize(Quat& q) noexcept {
  const float n = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
  if (n > 1e-8f) {
    const float inv = 1.0f / n;
    q.x *= inv; q.y *= inv; q.z *= inv; q.w *= inv;
  } else {
    q.x = q.y = q.z = 0.0f; q.w = 1.0f;
  }
}

}  // namespace

PaperCombustion3DSolver::PaperCombustion3DSolver(const PaperBurnConfig& cfg) {
  // Allocate mesh/wisp buffers once up front.
  flake_local_pos_.reserve(131072);
  flake_local_rest_.reserve(131072);
  flake_local_normal_.reserve(131072);
  flake_local_char_.reserve(65536);
  flake_local_solid_.reserve(65536);
  flake_indices_.reserve(196608);
  wisp_pos_.assign(static_cast<std::size_t>(wispVertCount()) * 3u, 0.0f);
  wisp_facing_.assign(static_cast<std::size_t>(wispVertCount()) * 3u, 0.0f);
  wisp_along_.assign(static_cast<std::size_t>(wispVertCount()) * 3u, 0.0f);
  wisp_look_.assign(static_cast<std::size_t>(wispVertCount()) * 4u, 0.0f);
  wall_light_rgba_.assign(static_cast<std::size_t>(kLightMapW * kLightMapH) * 4u, 0u);
  sheet_light_rgba_.assign(static_cast<std::size_t>(kLightMapW * kLightMapH) * 4u, 0u);
  specs_.resize(kMaxSpecks);
  specks_.resize(kMaxSpecks);
  configure(cfg);
}

void PaperCombustion3DSolver::configure(const PaperBurnConfig& cfg) {
  cfg_ = cfg;
  switch (cfg_.preset) {
    case PaperBurnPreset::DryLetterSheet:
      cfg_.half_width_cm = 7.40;
      cfg_.half_height_cm = 5.20;
      if (cfg_.pace_scale == 1.0) cfg_.pace_scale = 1.35;
      break;
    case PaperBurnPreset::ThinTissueWisp:
      cfg_.half_width_cm = 5.80;
      cfg_.half_height_cm = 4.40;
      if (cfg_.pace_scale == 1.0) cfg_.pace_scale = 1.65;
      break;
    case PaperBurnPreset::WindFannedPhoto:
      cfg_.half_width_cm = 7.60;
      cfg_.half_height_cm = 5.50;
      cfg_.wind_leven = std::max(cfg_.wind_leven, 0.58);
      cfg_.ambient_draft_cm_s = std::max(cfg_.ambient_draft_cm_s, 26.0);
      cfg_.wind_fan_enabled = true;
      if (cfg_.pace_scale == 1.0) cfg_.pace_scale = 1.15;
      break;
    case PaperBurnPreset::CoatedPhotoPrint:
    default:
      cfg_.half_width_cm = 7.60;
      cfg_.half_height_cm = 5.50;
      break;
  }
  cfg_.half_width_cm = clampD(cfg_.half_width_cm, 2.0, 18.0);
  cfg_.half_height_cm = clampD(cfg_.half_height_cm, 1.8, 14.0);
  cfg_.wind_leven = clampD(cfg_.wind_leven, 0.02, 0.90);
  cfg_.pace_scale = clampD(cfg_.pace_scale, 0.15, 4.0);
  cfg_.ambient_draft_cm_s = clampD(cfg_.ambient_draft_cm_s, 0.0, 60.0);
  cfg_.gravity_cm_s2 = clampD(cfg_.gravity_cm_s2, 40.0, 980.0);
  rng_ = cfg_.seed | 1u;
  reset();
}

void PaperCombustion3DSolver::reset() {
  nx_ = std::max(8, static_cast<int>(std::lround(2.0 * cfg_.half_width_cm / kCellCm)));
  ny_ = std::max(8, static_cast<int>(std::lround(2.0 * cfg_.half_height_cm / kCellCm)));
  w_ = nx_ + 2;
  pw_ = (nx_ + kBlock - 1) / kBlock + 2;
  ph_ = (ny_ + kBlock - 1) / kBlock;

  x0_ = nx_; x1_ = 0; y0_ = ny_; y1_ = 0;
  bx0_ = nx_; bx1_ = 0; by0_ = ny_; by1_ = 0;
  lit_ = false;
  flaming_ = 0.0f;
  glowing_ = 0.0f;
  clock_ = 0.0f;
  burn_rate_ = wanted_rate_ = 1.0f;
  looked_ = 0;
  unmeasured_ = 0;
  crumbled_cells_ = 0;
  init_cells_ = nx_ * ny_;
  rate_multiplier_ = 1.0f;
  bias_ux_ = 0.0f;

  sum_ = {};
  sum_.active_flakes = 0;
  fire_power_smooth_ = 0.0f;
  hist_timer_ = 0.0f;
  piece_tick_ = 0;
  wisp_time_ = 0.0f;
  history_.clear();
  fire_blocks_.fill({});
  fire_x_acc_.fill(0.0f);
  fire_y_acc_.fill(0.0f);
  fire_p_acc_.fill(0.0f);
  crack_tips_.clear();
  crack_tips_.reserve(64);

  initBurnField();
  initSheet();

  // Clear flakes, specks, wisps.
  flakes_.clear();
  body_to_flake_slot_.clear();
  next_flake_id_ = 1;
  flake_local_pos_.clear();
  flake_local_rest_.clear();
  flake_local_normal_.clear();
  flake_local_char_.clear();
  flake_local_solid_.clear();
  flake_indices_.clear();
  flake_poses_.clear();
  for (auto& s : specs_) s = {};
  for (auto& s : specks_) s = {};
  for (auto& w : wisps_) w = {};
  std::fill(wisp_look_.begin(), wisp_look_.end(), 0.0f);
  std::fill(wisp_pos_.begin(), wisp_pos_.end(), 0.0f);
  std::fill(wall_light_rgba_.begin(), wall_light_rgba_.end(), 0u);
  std::fill(sheet_light_rgba_.begin(), sheet_light_rgba_.end(), 0u);
  wisp_living_ = 0;

  updateSummary();
}

void PaperCombustion3DSolver::initBurnField() {
  const std::size_t n = static_cast<std::size_t>(w_) * static_cast<std::size_t>(ny_ + 2);
  T_.assign(n, 0.0f);
  next_T_.assign(n, 0.0f);
  F_.assign(n, 0.0f);
  C_.assign(n, 0.0f);
  S_.assign(n, 0.0f);
  Y_.assign(n, 0.0f);
  speed_.assign(n, 1.0f);
  D_.assign(n, 9.0f);
  next_D_.assign(n, 0.0f);
  limit_.assign(n, 1.0f);

  const std::size_t pn = static_cast<std::size_t>(pw_) * static_cast<std::size_t>(ph_);
  gas_.assign(pn, 0.0f);
  rising_.assign(pn, 0.0f);
  plume_.assign(pn, 0.0f);
  licking_.assign(pn, 0.0f);
  soot_.assign(pn, 0.0f);
  gas_grid_.assign(pn * 4u, 0.0f);

  burn_pixels_.assign(static_cast<std::size_t>(nx_ * ny_) * 4u, 0u);
  stain_pixels_.assign(static_cast<std::size_t>(nx_ * ny_) * 4u, 0u);
  gas3d_rgba_.assign(static_cast<std::size_t>(kGasNx * kGasNy * kGasNz) * 4u, 0.0f);

  const float preset_speed = (cfg_.preset == PaperBurnPreset::ThinTissueWisp) ? 1.40f
                             : (cfg_.preset == PaperBurnPreset::DryLetterSheet ? 1.25f : 1.0f);

  for (int j = 1; j <= ny_; ++j) {
    for (int i = 1; i <= nx_; ++i) {
      const std::size_t k = idxB(i, j);
      const double x = i * kCellCm;
      const double y = j * kCellCm;
      F_[k] = 1.0f;
      C_[k] = 1.0f;
      const float broad = valueNoise2(x * 0.55, y * 0.55, cfg_.seed + 1u);
      const float mid = valueNoise2(x * 1.90 + 40.0, y * 1.90, cfg_.seed + 2u);
      const float fine = valueNoise2(x * 6.00 + 90.0, y * 6.00, cfg_.seed + 3u);
      const float n01 = 0.5f + 0.5f * (0.45f * broad + 0.35f * mid + 0.20f * fine);
      speed_[k] = preset_speed * (0.35f + 1.30f * n01);
      // Keep burn speed positive
      speed_[k] = std::max(0.22f, speed_[k]);
      const float lim_n = valueNoise2(x * 1.10, y * 1.10 + 70.0, cfg_.seed + 4u);
      const float lim_f = valueNoise2(x * 5.00, y * 5.00 + 20.0, cfg_.seed + 5u);
      const float p = std::max(0.0f, lim_n);
      limit_[k] = 0.70f + 0.95f * std::pow(p, 1.4f) + 0.09f * lim_f;
    }
  }
  // Use local stiffness modifier via mate stiffness in sheet
  writeBurnPixels(1, nx_, 1, ny_);
}

void PaperCombustion3DSolver::initSheet() {
  // PBD grid spacing = 1.72 mm (~4 burn cells)
  dx_sh_ = static_cast<float>(kCellCm * kSheetSpacingDiv);
  dy_sh_ = dx_sh_;
  gx_ = std::max(6, static_cast<int>(std::lround(2.0 * cfg_.half_width_cm / dx_sh_)) + 1);
  gy_ = std::max(6, static_cast<int>(std::lround(2.0 * cfg_.half_height_cm / dy_sh_)) + 1);
  dx_sh_ = static_cast<float>(2.0 * cfg_.half_width_cm / (gx_ - 1));
  dy_sh_ = static_cast<float>(2.0 * cfg_.half_height_cm / (gy_ - 1));
  n_sheet_ = gx_ * gy_;
  sum_.sheet_links = 0;
  sum_.broken_links = 0;

  sh_pos_.assign(static_cast<std::size_t>(n_sheet_) * 4u, 0.0f);
  sh_old_.assign(static_cast<std::size_t>(n_sheet_) * 3u, 0.0f);
  sh_rest_.assign(static_cast<std::size_t>(n_sheet_) * 3u, 0.0f);
  sh_shape_.assign(static_cast<std::size_t>(n_sheet_) * 3u, 0.0f);
  sh_work_.assign(static_cast<std::size_t>(n_sheet_) * 4u, 0.0f);
  sh_normal_.assign(static_cast<std::size_t>(n_sheet_) * 3u, 0.0f);
  sh_char_.assign(n_sheet_, 0.0f);
  sh_heat_.assign(n_sheet_, 0.0f);
  sh_solid_.assign(n_sheet_, 1.0f);
  sh_solid_member_.assign(n_sheet_, 1u);
  sh_soft_.assign(n_sheet_, 0.0f);
  sh_curl_.assign(n_sheet_, 0.0f);
  sh_away_x_.assign(n_sheet_, 1.0f);
  sh_away_y_.assign(n_sheet_, 0.0f);
  sh_temper_.assign(n_sheet_, 1.0f);
  sh_warmth_.assign(n_sheet_, 0.0f);
  sh_dry_.assign(n_sheet_, 0.0f);
  sh_ripple_.assign(n_sheet_, 0.0f);
  sh_member_.assign(n_sheet_, 1u);
  sh_cells_valid_.assign(n_sheet_, 0u);
  sh_body_id_.assign(n_sheet_, 0u);
  sh_pull_bytes_.assign(n_sheet_, 0u);
  sh_shade_bytes_.assign(n_sheet_, 255u);
  sh_shade_acc_.assign(n_sheet_, 1.0f);
  sh_cell_idx_.assign(n_sheet_, 0);
  sh_nearby_.assign(n_sheet_, 0);
  sh_shade_cursor_ = 0;

  const float curl_r = (cfg_.preset == PaperBurnPreset::CoatedPhotoPrint ||
                        cfg_.preset == PaperBurnPreset::WindFannedPhoto)
                           ? static_cast<float>(kCurlRadius)
                           : (cfg_.preset == PaperBurnPreset::ThinTissueWisp ? 32.0f : 75.0f);

  for (int j = 0; j < gy_; ++j) {
    for (int i = 0; i < gx_; ++i) {
      const int k = j * gx_ + i;
      const float x = static_cast<float>(-cfg_.half_width_cm + i * dx_sh_);
      const float y = static_cast<float>(-cfg_.half_height_cm + j * dy_sh_);
      const float z = (x * x) / (2.0f * curl_r) +
                      (y * y) / (2.0f * curl_r * 3.2f) +
                      x * y * 0.0011f +
                      0.010f * valueNoise2(x * 0.83 + 0.4, y * 0.83 + 0.9, cfg_.seed + 11u) +
                      0.006f * valueNoise2(x * 1.07, y * 1.07 + 2.3, cfg_.seed + 12u) -
                      0.18f;
      sh_cell_idx_[k] = indexPaper(x, y);
      sh_old_[k * 3 + 0] = x;
      sh_old_[k * 3 + 1] = y;
      sh_old_[k * 3 + 2] = z;
      sh_rest_[k * 3 + 0] = x;
      sh_rest_[k * 3 + 1] = y;
      sh_rest_[k * 3 + 2] = z;
      sh_shape_[k * 3 + 0] = x;
      sh_shape_[k * 3 + 1] = y;
      sh_shape_[k * 3 + 2] = z;
      sh_pos_[k * 4 + 0] = x;
      sh_pos_[k * 4 + 1] = y;
      sh_pos_[k * 4 + 2] = z;
      sh_pos_[k * 4 + 3] = 1.0f;
      sh_normal_[k * 3 + 0] = 0.0f;
      sh_normal_[k * 3 + 1] = 0.0f;
      sh_normal_[k * 3 + 2] = 1.0f;

      const float wx = x + 0.9f * valueNoise2(x * 0.35 + 70.0, y * 0.35, cfg_.seed + 13u);
      const float wy = y + 0.9f * valueNoise2(x * 0.35, y * 0.35 + 70.0, cfg_.seed + 14u);
      sh_ripple_[k] = 0.95f * valueNoise2(wx * 0.62 + 20.0, wy * 0.62 + 40.0, cfg_.seed + 15u) +
                      0.22f * valueNoise2(wx * 1.35 + 60.0, wy * 1.35, cfg_.seed + 16u);
      sh_temper_[k] = 0.66f + 0.50f * valueNoise2(x * 0.9 + 9.0, y * 0.9, cfg_.seed + 17u) +
                      0.28f * valueNoise2(x * 2.4, y * 2.4 + 30.0, cfg_.seed + 18u);
    }
  }

  // Build structural X/Y links and non-structural diagonal shear links.
  struct RawLink {
    std::uint16_t a, b;
    std::uint8_t structural;
  };
  std::vector<RawLink> raw;
  raw.reserve(static_cast<std::size_t>(n_sheet_) * 4u);
  sh_right_.assign(n_sheet_, -1);
  sh_up_.assign(n_sheet_, -1);
  sh_rise_.assign(n_sheet_, -1);
  sh_fall_.assign(n_sheet_, -1);

  auto add_link = [&](int ka, int kb, bool structural) {
    const int l = static_cast<int>(raw.size());
    raw.push_back({static_cast<std::uint16_t>(ka), static_cast<std::uint16_t>(kb),
                   structural ? std::uint8_t{1} : std::uint8_t{0}});
    return l;
  };
  for (int j = 0; j < gy_; ++j) {
    for (int i = 0; i < gx_; ++i) {
      const int k = j * gx_ + i;
      if (i + 1 < gx_) sh_right_[k] = add_link(k, k + 1, true);
      if (j + 1 < gy_) sh_up_[k] = add_link(k, k + gx_, true);
      if (i + 1 < gx_ && j + 1 < gy_) {
        sh_rise_[k] = add_link(k, k + gx_ + 1, false);
        sh_fall_[k + gx_] = add_link(k + 1, k + gx_, false);
      }
    }
  }
  n_links_ = static_cast<int>(raw.size());
  sh_a_.resize(n_links_);
  sh_b_.resize(n_links_);
  sh_structural_.resize(n_links_);
  sh_whole_.assign(n_links_, 1u);
  sh_whole_cur_.assign(n_links_, 1u);
  sh_length_.resize(n_links_);
  for (int l = 0; l < n_links_; ++l) {
    sh_a_[l] = raw[l].a;
    sh_b_[l] = raw[l].b;
    sh_structural_[l] = raw[l].structural;
    const int a = raw[l].a * 3, b = raw[l].b * 3;
    const float ddx = sh_rest_[a] - sh_rest_[b];
    const float ddy = sh_rest_[a + 1] - sh_rest_[b + 1];
    const float ddz = sh_rest_[a + 2] - sh_rest_[b + 2];
    sh_length_[l] = std::sqrt(ddx * ddx + ddy * ddy + ddz * ddz);
  }
  sum_.sheet_links = n_links_;
  sheet_time_ = 0.0f;
  sheet_motion_ = 0.0f;
  sheet_undried_ = 0.0f;
  sheet_dries_ = false;
}

int PaperCombustion3DSolver::indexPaper(double x_cm, double y_cm) const noexcept {
  int i = static_cast<int>(std::floor((x_cm + cfg_.half_width_cm) / kCellCm)) + 1;
  int j = static_cast<int>(std::floor((y_cm + cfg_.half_height_cm) / kCellCm)) + 1;
  i = std::clamp(i, 1, nx_);
  j = std::clamp(j, 1, ny_);
  return j * w_ + i;
}

void PaperCombustion3DSolver::heatPaper(double x_cm, double y_cm, double radius_cm, double amount) {
  const double r_safe = std::max(0.1, radius_cm);
  const double ci = (x_cm + cfg_.half_width_cm) / kCellCm + 0.5;
  const double cj = (y_cm + cfg_.half_height_cm) / kCellCm + 0.5;
  const int r = static_cast<int>(std::ceil(2.2 * r_safe / kCellCm));
  const int i0 = std::max(1, static_cast<int>(std::floor(ci - r)));
  const int i1 = std::min(nx_, static_cast<int>(std::ceil(ci + r)));
  const int j0 = std::max(1, static_cast<int>(std::floor(cj - r)));
  const int j1 = std::min(ny_, static_cast<int>(std::ceil(cj + r)));
  if (i0 > i1 || j0 > j1) return;
  for (int j = j0; j <= j1; ++j) {
    for (int i = i0; i <= i1; ++i) {
      const std::size_t k = idxB(i, j);
      if (C_[k] <= 0.0f) continue;
      const double dx = (i - ci) * kCellCm;
      const double dy = (j - cj) * kCellCm;
      const double d2 = (dx * dx + dy * dy) / (r_safe * r_safe);
      const float boost = static_cast<float>(amount * std::exp(-1.6 * d2) * std::max(0.0, 1.25 - T_[k]));
      T_[k] = clampF(T_[k] + boost, 0.0f, static_cast<float>(kHeatRange) * 1.2f);
    }
  }
  x0_ = std::max(1, std::min(x0_, i0));
  x1_ = std::min(nx_, std::max(x1_, i1));
  y0_ = std::max(1, std::min(y0_, j0));
  y1_ = std::min(ny_, std::max(y1_, j1));
}

void PaperCombustion3DSolver::cutPaper(double xa, double ya, double xb, double yb) {
  const double len = std::hypot(xb - xa, yb - ya);
  const int steps = std::max(1, static_cast<int>(std::ceil(len / (kCellCm * 0.6))));
  for (int s = 0; s <= steps; ++s) {
    const double t = static_cast<double>(s) / steps;
    const int k = indexPaper(xa + (xb - xa) * t, ya + (yb - ya) * t);
    const int i = k % w_;
    C_[k] = 0.0f;
    if (i + 1 < w_) C_[k + 1] = 0.0f;
  }
  writeBurnPixels(1, nx_, 1, ny_);
  updateSummary();
}

void PaperCombustion3DSolver::erasePaper(double x_cm, double y_cm, double rx_cm, double ry_cm) {
  const int a = indexPaper(x_cm - rx_cm, y_cm - ry_cm);
  const int b = indexPaper(x_cm + rx_cm, y_cm + ry_cm);
  const int i0 = a % w_, i1 = b % w_;
  const int j0 = a / w_, j1 = b / w_;
  for (int j = j0; j <= j1; ++j) {
    for (int i = i0; i <= i1; ++i) C_[idxB(i, j)] = 0.0f;
  }
  writeBurnPixels(i0, i1, j0, j1);
  updateSummary();
}

void PaperCombustion3DSolver::fanPaper(double x_cm, double y_cm, double rx_cm, double ry_cm, double factor) {
  const int a = indexPaper(x_cm - rx_cm, y_cm - ry_cm);
  const int b = indexPaper(x_cm + rx_cm, y_cm + ry_cm);
  const int i0 = a % w_, i1 = b % w_;
  const int j0 = a / w_, j1 = b / w_;
  for (int j = j0; j <= j1; ++j) {
    for (int i = i0; i <= i1; ++i) speed_[idxB(i, j)] *= static_cast<float>(factor);
  }
}

void PaperCombustion3DSolver::igniteDemo() {
  // Ignite bottom edge strip (simulating a held lighter/match across ~2.2 cm at 70 steps/sec)
  const double by = -0.84 * cfg_.half_height_cm;
  const int n_pts = (cfg_.preset == PaperBurnPreset::ThinTissueWisp) ? 7 : 5;
  const double span = (cfg_.preset == PaperBurnPreset::ThinTissueWisp) ? 2.4 : 1.8;
  for (int rep = 0; rep < 8; ++rep) {
    for (int k = 0; k < n_pts; ++k) {
      const double t = (n_pts > 1) ? (static_cast<double>(k) / (n_pts - 1) - 0.5) : 0.0;
      heatPaper(t * span, by, 0.42, 0.85);
    }
  }
  if (cfg_.preset == PaperBurnPreset::WindFannedPhoto) {
    heatPaper(-0.48 * cfg_.half_width_cm, -0.52 * cfg_.half_height_cm, 0.42, 0.85);
  }
}

void PaperCombustion3DSolver::climbGas(double dt, double ux, double uy) {
  const int up = (uy < 0.0) ? -1 : 1;
  const double lean = clampD(cfg_.wind_leven + ux / std::max(0.2, std::abs(uy)), -1.0, 1.0);
  const double size = kBlock * kCellCm;
  const float on_paper = static_cast<float>(std::exp(-size / 0.8));
  const float over_hole = static_cast<float>(std::exp(-size / 0.35));
  const float high = static_cast<float>(std::exp(-size / 2.6));
  const float steep = 1.0f;
  const float follow = static_cast<float>(1.0 - std::exp(-dt * 9.0));

  for (int n = 0; n < ph_; ++n) {
    const int j = (up > 0) ? n : (ph_ - 1 - n);
    const std::size_t row = static_cast<std::size_t>(j) * static_cast<std::size_t>(pw_);
    const double y = j * size;
    const int from = (n > 0) ? (j - up) : -1;
    const double shift = lean + 0.20 * std::sin(y * 1.3 - clock_ * 5.1) + 0.15 * std::sin(y * 2.9 - clock_ * 8.3 + 2.0);
    const int cell_row = std::min(ny_, j * kBlock + 2) * w_;
    const double lap = 2.1 * std::sin(y * 0.9 - clock_ * 2.3) + clock_ * 1.1;
    const float s = static_cast<float>(std::min(1.0, std::abs(shift)));

    for (int i = 1; i < pw_ - 1; ++i) {
      const std::size_t idx = row + static_cast<std::size_t>(i);
      float g = gas_[idx];
      float tip = g;
      if (from >= 0) {
        const std::size_t fr = static_cast<std::size_t>(from) * static_cast<std::size_t>(pw_);
        const std::size_t side_i = (shift > 0.0) ? static_cast<std::size_t>(i - 1) : static_cast<std::size_t>(i + 1);
        const float side = rising_[fr + side_i];
        const float beside = licking_[fr + side_i];
        const float straight = 0.05f * rising_[fr + i - 1] + 0.90f * rising_[fr + i] + 0.05f * rising_[fr + i + 1];
        tip += (licking_[fr + i] + (beside - licking_[fr + i]) * std::min(1.0f, s * 1.3f)) * high;
        const int ccol = std::min(nx_, std::max(1, i * kBlock - 2));
        const bool has_p = C_[static_cast<std::size_t>(cell_row + ccol)] > 0.0f;
        g += (straight + (side - straight) * s) * (has_p ? on_paper : over_hole);
      }
      rising_[idx] = g;
      licking_[idx] = tip;
      if (tip > 0.0f) {
        const float touch = 0.5f + 0.5f * static_cast<float>(std::sin(i * 0.83 + lap));
        soot_[idx] += (1.0f - soot_[idx]) * static_cast<float>(dt) * static_cast<float>(kSootRate) *
                      steep * touch * touch * 2.0f * tip / (tip + 1.2f);
      }
      const float flame = steep * g / (g + 0.5f);
      plume_[idx] += (flame - plume_[idx]) * follow;
    }
  }
}

void PaperCombustion3DSolver::substepBurn(double dt, double ux, double uy, bool last) {
  const int margin = 3;
  const int gx0 = std::max(1, x0_ - margin), gx1 = std::min(nx_, x1_ + margin);
  const int gy0 = std::max(1, y0_ - margin), gy1 = std::min(ny_, y1_ + margin);
  auto& T = T_;
  auto& nextT = next_T_;
  const float dtf = static_cast<float>(dt);
  const float kCond = static_cast<float>(kConduct * dtf / (kCellCm * kCellCm));
  const float cool_k = static_cast<float>(kCooling * dtf);
  const float plume_k = static_cast<float>(kPlume * dtf);

  int nx0 = nx_, nx1 = 0, ny0 = ny_, ny1 = 0;
  float gas_block_total = 0.0f;
  float glow_area = 0.0f;

  for (int j = gy0; j <= gy1; ++j) {
    for (int i = gx0; i <= gx1; ++i) {
      const std::size_t k = idxB(i, j);
      const float c = C_[k];
      if (c <= 0.0f) {
        nextT[k] = 0.0f;
        continue;
      }
      const float t_l = T[k - 1];
      const float t_r = T[k + 1];
      const float t_d = T[k - static_cast<std::size_t>(w_)];
      const float t_u = T[k + static_cast<std::size_t>(w_)];

      // 1. Solid-only 4-neighbor thermal conduction + convective cooling (matching nk412/burn)
      float flow = 0.0f;
      if (C_[k - 1] > 0.0f) flow += t_l - T[k];
      if (C_[k + 1] > 0.0f) flow += t_r - T[k];
      if (C_[k - static_cast<std::size_t>(w_)] > 0.0f) flow += t_d - T[k];
      if (C_[k + static_cast<std::size_t>(w_)] > 0.0f) flow += t_u - T[k];
      float t = T[k] + flow * kCond - cool_k * T[k];
      float change = 0.0f;

      // 2. Plume flame heating from coarse block directly above/beside cell
      const int pi = std::clamp((i - 1) / kBlock + 1, 0, pw_ - 1);
      const int pj = std::clamp((j - 1) / kBlock, 0, ph_ - 1);
      const float flame = plume_[static_cast<std::size_t>(pj) * pw_ + pi];
      if (t < 0.9f && flame > 0.0f) {
        change += plume_k * flame * speed_[k] * (0.9f - t);
      }
      if (t <= 0.002f && flame <= 0.01f && (t_l + t_r + t_d + t_u) <= 0.008f) {
        nextT[k] = t;
        continue;
      }
      float f = F_[k];
      float gas_here = 0.0f;

      // 3. Pyrolysis: solid fuel -> flue gas + flame heat
      if (f > 0.0f && t > 0.42f) {
        const float sp = speed_[k];
        const float burnt = std::min(f, static_cast<float>(kPyrolysis) * sp * dtf *
                                            std::min(1.0f, (t - 0.42f) * 3.2f) * (0.12f + f));
        F_[k] = f - burnt;
        change += static_cast<float>(kFlameHeat) * burnt;
        gas_here += burnt;
        if (last && burnt > 0.0f) {
          const int columns = (nx_ >= ny_) ? 4 : 2;
          const int bx_c = std::clamp((i - 1) * columns / nx_, 0, columns - 1);
          const int by_c = std::clamp((j - 1) * (8 / columns) / ny_, 0, (8 / columns) - 1);
          const int bid = std::clamp(bx_c + columns * by_c, 0, 7);
          fire_p_acc_[bid] += burnt;
          fire_x_acc_[bid] += burnt * static_cast<float>(i * kCellCm - cfg_.half_width_cm);
          fire_y_acc_[bid] += burnt * static_cast<float>(j * kCellCm - cfg_.half_height_cm);
          gas_block_total += burnt;
        }
      }

      // 4. Char crumble into holes once distance from sound paper exceeds local limit
      if (f < 0.45f && t > 0.20f && c > 0.0f) {
        const float over = D_[k] - limit_[k];
        if (over > 0.0f) {
          const float eaten = std::min(c, static_cast<float>(kCrumble) * dtf * std::min(1.0f, over * 12.0f));
          const float nc = (c - eaten < 0.02f) ? 0.0f : (c - eaten);
          C_[k] = nc;
          change += static_cast<float>(kGlowHeat) * eaten;
          if (last && nc == 0.0f) ++crumbled_cells_;
        }
      }
      if (f < 0.45f && t > 0.20f && C_[k] > 0.02f) {
        glow_area += C_[k] * static_cast<float>(kCellCm * kCellCm) / std::max(dtf, 1.0e-4f);
      }

      // 5. Scorch softening wave ahead of fire
      if (t > 0.24f && S_[k] < 1.0f) {
        const float dm = std::min(1.0f, (t - 0.24f) * (t - 0.24f) * 14.0f);
        S_[k] += (1.0f - S_[k]) * dtf * 16.0f * dm;
      }
      // 6. Yellow-brown stain wave ahead of scorch
      if (t > 0.03f) {
        const float x = std::min(1.0f, (t - 0.03f) / 0.50f);
        const float brown = x * (1.6f - 0.6f * x);
        if (brown > Y_[k]) Y_[k] += (brown - Y_[k]) * std::min(1.0f, dtf * 14.0f);
      }

      t = std::max(0.0f, t + change);
      nextT[k] = std::min(t, static_cast<float>(kHeatRange) * 1.05f);

      if (nextT[k] > 0.004f || C_[k] > 0.02f) {
        if (i < nx0) nx0 = i;
        if (i > nx1) nx1 = i;
        if (j < ny0) ny0 = j;
        if (j > ny1) ny1 = j;
      }
      if (gas_here > 0.0f) {
        const std::size_t pidx = static_cast<std::size_t>(pj) * pw_ + pi;
        gas_[pidx] += gas_here / dtf / static_cast<float>(kBlock * kBlock);
        if (last) {
          gas_grid_[pidx * 4u + 0u] += gas_here / dtf / static_cast<float>(kBlock * kBlock);
          gas_grid_[pidx * 4u + 1u] += static_cast<float>(i * kCellCm);
          gas_grid_[pidx * 4u + 2u] += static_cast<float>(j * kCellCm);
          gas_grid_[pidx * 4u + 3u] += gas_here;
        }
      }
    }
  }

  T_.swap(next_T_);
  for (int j = gy0; j <= gy1; ++j) {
    std::fill(next_T_.begin() + static_cast<std::ptrdiff_t>(j * w_ + gx0),
              next_T_.begin() + static_cast<std::ptrdiff_t>(j * w_ + gx1 + 1), 0.0f);
  }
  x0_ = nx0; x1_ = nx1; y0_ = ny0; y1_ = ny1;

  if (gas_block_total > 0.0f) {
    lit_ = true;
    if (last) {
      flaming_ = gas_block_total * static_cast<float>(kCellCm * kCellCm) / std::max(dtf, 1.0e-4f);
      glowing_ = glow_area;
      // Convert accumulated block sums to centroids
      for (int bid = 0; bid < 8; ++bid) {
        if (fire_p_acc_[bid] > 1e-7f) {
          fire_blocks_[bid].power = fire_p_acc_[bid];
          fire_blocks_[bid].x_cm = fire_x_acc_[bid] / fire_p_acc_[bid];
          fire_blocks_[bid].y_cm = fire_y_acc_[bid] / fire_p_acc_[bid];
        } else {
          fire_blocks_[bid].power *= 0.5f;
        }
      }
      if (crumbled_cells_ >= 20 && (rng_ & 7u) == 0u) {
        // Spawn an ember or ash speck from a burning fire block continuously during combustion
        for (const auto& b : fire_blocks_) {
          if (b.power > 0.008f) {
            const bool make_ember = ((rng_ >> 4u) & 3u) != 0u;
            spawnSpeck(b.x_cm + (rand01() - 0.5f) * 1.4f, b.y_cm + 0.25f, 0.38f, make_ember);
            break;
          }
        }
      }
    }
  }
  (void)ux;
  (void)uy;
}

void PaperCombustion3DSolver::computeDistance() {
  const int margin = 8;
  const int x0 = std::max(1, x0_ - margin), x1 = std::min(nx_, x1_ + margin);
  const int y0 = std::max(1, y0_ - margin), y1 = std::min(ny_, y1_ + margin);
  if (x0 > x1 || y0 > y1) return;
  const float side = static_cast<float>(kCellCm * 0.96);
  const float corner = static_cast<float>(kCellCm * 1.36);
  const float far_d = 9.0f;

  for (int i = x0 - 1; i <= x1 + 1; ++i) {
    if (i >= 0 && i < w_) {
      next_D_[static_cast<std::size_t>((y0 - 1) * w_ + i)] = (y0 > 1) ? 0.0f : far_d;
      next_D_[static_cast<std::size_t>((y1 + 1) * w_ + i)] = (y1 < ny_) ? 0.0f : far_d;
    }
  }
  for (int j = y0 - 1; j <= y1 + 1; ++j) {
    if (j >= 0 && j <= ny_ + 1) {
      next_D_[static_cast<std::size_t>(j * w_ + (x0 - 1))] = (x0 > 1) ? 0.0f : far_d;
      next_D_[static_cast<std::size_t>(j * w_ + (x1 + 1))] = (x1 < nx_) ? 0.0f : far_d;
    }
  }
  for (int j = y0; j <= y1; ++j) {
    for (int i = x0; i <= x1; ++i) {
      const std::size_t k = idxB(i, j);
      if (F_[k] > 0.5f) { next_D_[k] = 0.0f; continue; }
      const float beside = std::min(next_D_[k - 1], next_D_[k - static_cast<std::size_t>(w_)]) + side;
      const float slant = std::min(next_D_[k - static_cast<std::size_t>(w_) - 1],
                                   next_D_[k - static_cast<std::size_t>(w_) + 1]) + corner;
      next_D_[k] = std::min(far_d, std::min(beside, slant));
    }
  }
  // Backward pass
  for (int j = y1; j >= y0; --j) {
    for (int i = x1; i >= x0; --i) {
      const std::size_t k = idxB(i, j);
      const float d = next_D_[k];
      if (d <= 0.0f) { D_[k] = 0.0f; continue; }
      const float beside = std::min(next_D_[k + 1], next_D_[k + static_cast<std::size_t>(w_)]) + side;
      const float slant = std::min(next_D_[k + static_cast<std::size_t>(w_) + 1],
                                   next_D_[k + static_cast<std::size_t>(w_) - 1]) + corner;
      next_D_[k] = std::min(d, std::min(beside, slant));
      D_[k] = std::min(next_D_[k], D_[k] + 9.0f);
    }
  }
  bx0_ = std::min(bx0_, std::max(1, x0_ - 4));
  bx1_ = std::max(bx1_, std::min(nx_, x1_ + 4));
  by0_ = std::min(by0_, std::max(1, y0_ - 4));
  by1_ = std::max(by1_, std::min(ny_, y1_ + 4));
}

void PaperCombustion3DSolver::growCracks() {
  if (x0_ > x1_) return;
  auto open_cell = [&](float fi, float fj, float from_i, float from_j) {
    const int a = std::clamp(static_cast<int>(std::floor(fi)), 1, nx_);
    const int b = std::clamp(static_cast<int>(std::floor(fj)), 1, ny_);
    C_[idxB(a, b)] = 0.0f;
    if (a != static_cast<int>(std::floor(from_i)) && b != static_cast<int>(std::floor(from_j))) {
      const int bf = std::clamp(static_cast<int>(std::floor(from_j)), 1, ny_);
      C_[idxB(a, bf)] = 0.0f;
    }
  };
  auto slope_at = [&](float fi, float fj, int reach, float& sx, float& sy) {
    const int ia = std::clamp(static_cast<int>(std::floor(fi + reach)), 1, nx_);
    const int ib = std::clamp(static_cast<int>(std::floor(fi - reach)), 1, nx_);
    const int ja = std::clamp(static_cast<int>(std::floor(fj + reach)), 1, ny_);
    const int jb = std::clamp(static_cast<int>(std::floor(fj - reach)), 1, ny_);
    sx = D_[idxB(ia, static_cast<int>(std::floor(fj)))] - D_[idxB(ib, static_cast<int>(std::floor(fj)))];
    sy = D_[idxB(static_cast<int>(std::floor(fi)), ja)] - D_[idxB(static_cast<int>(std::floor(fi)), jb)];
  };

  // Advance existing crack tips toward sound paper
  for (int n = static_cast<int>(crack_tips_.size()) - 1; n >= 0; --n) {
    auto& tip = crack_tips_[static_cast<std::size_t>(n)];
    bool dead = false;
    for (int s = 0; s < 3 && !dead; ++s) {
      const int k = idxB(std::clamp(static_cast<int>(tip.i), 1, nx_), std::clamp(static_cast<int>(tip.j), 1, ny_));
      if (D_[k] < static_cast<float>(kCrackLag)) { dead = true; break; }
      float sx = 0.0f, sy = 0.0f;
      slope_at(tip.i, tip.j, 4, sx, sy);
      const float mag = std::hypot(sx, sy);
      if (mag > 0.02f) {
        tip.x += (-sx / mag - tip.x) * 0.10f + randSigned() * 0.13f;
        tip.y += (-sy / mag - tip.y) * 0.10f + randSigned() * 0.13f;
      }
      const float l = std::hypot(tip.x, tip.y);
      const float inv_l = (l > 1e-5f) ? (1.0f / l) : 1.0f;
      const float oi = tip.i, oj = tip.j;
      tip.i += tip.x * inv_l * 0.8f;
      tip.j += tip.y * inv_l * 0.8f;
      tip.left -= 0.8f * static_cast<float>(kCellCm);
      if (tip.left < 0.0f || mag <= 0.02f || tip.i < 1.0f || tip.j < 1.0f || tip.i > nx_ || tip.j > ny_) {
        dead = true;
        break;
      }
      open_cell(tip.i, tip.j, oi, oj);
    }
    if (dead) {
      crack_tips_.erase(crack_tips_.begin() + n);
    }
  }

  // Spawn new cracks along D ~ CRACK_LAG
  if (crack_tips_.size() >= 48) return;
  for (int attempt = 0; attempt < 60; ++attempt) {
    const int i = x0_ + static_cast<int>(rand01() * static_cast<float>(std::max(1, x1_ - x0_)));
    const int j = y0_ + static_cast<int>(rand01() * static_cast<float>(std::max(1, y1_ - y0_)));
    const int k = idxB(i, j);
    if (C_[k] <= 0.0f || F_[k] > 0.40f || D_[k] < static_cast<float>(kCrackLag) ||
        D_[k] > static_cast<float>(kCrackLag + 0.10)) {
      continue;
    }
    const float room = static_cast<float>(0.34 + 0.62 * rand01()) / static_cast<float>(kCellCm);
    const float room2 = room * room;
    bool too_near = false;
    for (const auto& t : crack_tips_) {
      const float dx = t.i - static_cast<float>(i), dy = t.j - static_cast<float>(j);
      if (dx * dx + dy * dy < room2) { too_near = true; break; }
    }
    if (too_near) continue;
    // Trace back to hole
    std::array<std::pair<float, float>, 45> path{};
    int plen = 0;
    float a = static_cast<float>(i), b = static_cast<float>(j);
    bool found = false;
    for (int s = 0; s < 45 && !found; ++s) {
      float sx = 0.0f, sy = 0.0f;
      slope_at(a, b, 3, sx, sy);
      const float mag = std::hypot(sx, sy);
      if (mag < 0.02f) break;
      a += sx / mag * 0.8f + randSigned() * 0.15f;
      b += sy / mag * 0.8f + randSigned() * 0.15f;
      if (a < 1.0f || b < 1.0f || a > nx_ || b > ny_) { found = true; break; }
      found = C_[idxB(static_cast<int>(a), static_cast<int>(b))] <= 0.0f;
      path[static_cast<std::size_t>(plen++)] = {a, b};
    }
    if (!found) continue;
    open_cell(static_cast<float>(i), static_cast<float>(j), static_cast<float>(i), static_cast<float>(j));
    for (int s = 0; s < plen; ++s) {
      const auto prev = (s > 0) ? path[static_cast<std::size_t>(s - 1)] : std::pair<float, float>{static_cast<float>(i), static_cast<float>(j)};
      open_cell(path[static_cast<std::size_t>(s)].first, path[static_cast<std::size_t>(s)].second, prev.first, prev.second);
    }
    float sx = 0.0f, sy = 0.0f;
    slope_at(static_cast<float>(i), static_cast<float>(j), 4, sx, sy);
    const float mag = std::hypot(sx, sy);
    const float inv_m = (mag > 1e-5f) ? (1.0f / mag) : 1.0f;
    CrackTip tip{};
    tip.i = static_cast<float>(i);
    tip.j = static_cast<float>(j);
    tip.x = -sx * inv_m;
    tip.y = -sy * inv_m;
    tip.left = 0.5f + 2.0f * rand01();
    tip.active = true;
    crack_tips_.push_back(tip);
    if (crack_tips_.size() >= 48) break;
  }
}

void PaperCombustion3DSolver::writeBurnPixels(int x0, int x1, int y0, int y1) {
  x0 = std::clamp(x0, 1, nx_);
  x1 = std::clamp(x1, 1, nx_);
  y0 = std::clamp(y0, 1, ny_);
  y1 = std::clamp(y1, 1, ny_);
  for (int j = y0; j <= y1; ++j) {
    for (int i = x0; i <= x1; ++i) {
      const std::size_t k = idxB(i, j);
      const std::size_t p = static_cast<std::size_t>(((j - 1) * nx_ + (i - 1)) * 4);
      const float t01 = clampF(T_[k] / static_cast<float>(kHeatRange), 0.0f, 1.0f);
      const float f01 = clampF(F_[k], 0.0f, 1.0f);
      const float c01 = clampF(C_[k], 0.0f, 1.0f);
      const float scorch01 = clampF(std::max(S_[k], 1.0f - F_[k]), 0.0f, 1.0f);
      const float dist01 = clampF(D_[k] / static_cast<float>(kDistRange), 0.0f, 1.0f);
      burn_pixels_[p + 0] = static_cast<std::uint8_t>(t01 * 255.0f + 0.5f);
      burn_pixels_[p + 1] = static_cast<std::uint8_t>(f01 * 255.0f + 0.5f);
      burn_pixels_[p + 2] = static_cast<std::uint8_t>(c01 * 255.0f + 0.5f);
      burn_pixels_[p + 3] = static_cast<std::uint8_t>(clampF(0.5f * (scorch01 + dist01), 0.0f, 1.0f) * 255.0f + 0.5f);
      const float browned01 = clampF(std::max(Y_[k], 1.0f - F_[k]), 0.0f, 1.0f);
      // Soot map from plume licking
      const int pi = std::clamp((i - 1) / kBlock + 1, 0, pw_ - 1);
      const int pj = std::clamp((j - 1) / kBlock, 0, ph_ - 1);
      const float so = clampF(soot_[static_cast<std::size_t>(pj) * pw_ + pi], 0.0f, 1.0f);
      stain_pixels_[p + 0] = static_cast<std::uint8_t>(browned01 * 255.0f + 0.5f);
      stain_pixels_[p + 1] = static_cast<std::uint8_t>(so * 255.0f + 0.5f);
      stain_pixels_[p + 2] = static_cast<std::uint8_t>(dist01 * 255.0f + 0.5f);
      stain_pixels_[p + 3] = 255u;
    }
  }
  // Update gas grid RGBA float [g, x_cm, y_cm, power]
  for (int pj = 0; pj < ph_; ++pj) {
    for (int pi = 0; pi < pw_; ++pi) {
      const std::size_t idx = static_cast<std::size_t>(pj) * pw_ + pi;
      const float g = clampF(gas_[idx], 0.0f, kMaxPlume);
      const float rise = clampF(rising_[idx], 0.0f, kMaxPlume);
      const float lick = clampF(licking_[idx], 0.0f, kMaxPlume);
      const float so = clampF(soot_[idx], 0.0f, 1.0f);
      gas_grid_[idx * 4u + 0u] = g;
      gas_grid_[idx * 4u + 1u] = rise;
      gas_grid_[idx * 4u + 2u] = lick;
      gas_grid_[idx * 4u + 3u] = so;
    }
  }
}

void PaperCombustion3DSolver::buildGas3D() {
  // Map the 2D climb plume into a 16x24x12 3D flame volume tightly wrapping the paper + rising flames:
  //   x in [-halfW, +halfW], y in [-halfH, +halfH + 10.0 cm], z in [-1.5, +1.5] cm.
  const float hw = static_cast<float>(cfg_.half_width_cm);
  const float hh = static_cast<float>(cfg_.half_height_cm);
  const float y_span = 2.0f * hh + 10.0f;
  for (int kz = 0; kz < kGasNz; ++kz) {
    const float zc = (static_cast<float>(kz) + 0.5f) / static_cast<float>(kGasNz);
    const float z_prof = std::exp(-std::pow((zc - 0.5f) * 3.8f, 2.0f));
    for (int ky = 0; ky < kGasNy; ++ky) {
      const float yn = (static_cast<float>(ky) + 0.5f) / static_cast<float>(kGasNy);
      const float y_cm = -hh + yn * y_span;
      const int pj = std::clamp(static_cast<int>(yn * static_cast<float>(ph_)), 0, ph_ - 1);
      for (int kx = 0; kx < kGasNx; ++kx) {
        const float xn = (static_cast<float>(kx) + 0.5f) / static_cast<float>(kGasNx);
        const float x_cm = -hw + xn * (2.0f * hw);
        // Wind lean shifts upper plume towards -X or +X depending on height above ignition
        const float lean_x = -cfg_.wind_leven * 0.12f * (y_cm + 0.5f * hh);
        const float xm_lean = std::clamp(x_cm + lean_x, -hw, hw);
        const float u_norm = (xm_lean + hw) / std::max(0.1f, 2.0f * hw);
        const int pi = std::clamp(1 + static_cast<int>(u_norm * static_cast<float>(pw_ - 2)), 0, pw_ - 1);
        const std::size_t idx = static_cast<std::size_t>(pj) * pw_ + pi;
        const float active_fire = clampF(rising_[idx] * 0.85f + plume_[idx] * 0.45f, 0.0f, 1.0f);
        const float lick_v = clampF(licking_[idx] * 0.75f, 0.0f, 1.0f);
        const float soot_v = clampF(soot_[idx] * 1.1f, 0.0f, 1.0f);
        // Smooth fade above the burning sheet: active flames rise ~5-7 cm, soot fades above 10 cm
        const float y_local = y_cm + hh;
        const float y_fade = smoothstepF(0.0f, 1.6f, y_local) * std::pow(std::max(0.0f, 1.0f - yn * 0.92f), 1.35f);
        const std::size_t o = static_cast<std::size_t>((kz * kGasNy + ky) * kGasNx + kx) * 4u;
        // Channels: R=flame density, G=gas/temp, B=soot absorption, A=licking
        gas3d_rgba_[o + 0u] = clampF(active_fire * z_prof * y_fade, 0.0f, 1.0f);
        gas3d_rgba_[o + 1u] = clampF(active_fire * 0.9f * z_prof * y_fade, 0.0f, 1.0f);
        gas3d_rgba_[o + 2u] = clampF(soot_v * z_prof * y_fade * 0.55f, 0.0f, 1.0f);
        gas3d_rgba_[o + 3u] = clampF(lick_v * z_prof * y_fade, 0.0f, 1.0f);
      }
    }
  }
}

void PaperCombustion3DSolver::stepBurn(double dt_s, double ux, double uy) {
  clock_ += static_cast<float>(dt_s);
  fire_x_acc_.fill(0.0f);
  fire_y_acc_.fill(0.0f);
  fire_p_acc_.fill(0.0f);
  climbGas(dt_s, ux, uy);

  // Adaptive hurry multiplier as paper runs out
  if ((looked_++ % kLookEvery) == 0) {
    float left = 0.0f;
    for (int j = 1; j <= ny_; ++j) {
      for (int i = 1; i <= nx_; ++i) {
        const std::size_t k = idxB(i, j);
        if (C_[k] > 0.0f) left += F_[k];
      }
    }
    const float frac = std::max(0.0f, 1.0f - left / static_cast<float>(std::max(1, init_cells_)) / static_cast<float>(kHurryFrom));
    const float s = frac * frac * (3.0f - 2.0f * frac);
    wanted_rate_ = 1.0f + (static_cast<float>(kHurry) - 1.0f) * s;
  }
  burn_rate_ += (wanted_rate_ - burn_rate_) * static_cast<float>(1.0 - std::exp(-dt_s * 1.8));

  const double dt_scaled = dt_s * kPace * static_cast<double>(burn_rate_ * rate_multiplier_) * cfg_.pace_scale;
  const int steps = std::max(1, static_cast<int>(std::ceil(dt_scaled / kMaxStep)));
  const double sub_dt = dt_scaled / static_cast<double>(steps);
  std::fill(gas_.begin(), gas_.end(), 0.0f);
  if (++unmeasured_ >= 10) {
    unmeasured_ = 0;
    computeDistance();
    growCracks();
    writeBurnPixels(1, nx_, 1, ny_);
  } else if (x0_ <= x1_) {
    writeBurnPixels(std::max(1, x0_ - 2), std::min(nx_, x1_ + 2),
                    std::max(1, y0_ - 2), std::min(ny_, y1_ + 2));
  }
  for (int s = 0; s < steps; ++s) {
    substepBurn(sub_dt, ux, uy, s == steps - 1);
  }
  // Update gas_grid_ after substep
  for (int pj = 0; pj < ph_; ++pj) {
    for (int pi = 0; pi < pw_; ++pi) {
      const std::size_t idx = static_cast<std::size_t>(pj) * pw_ + pi;
      gas_grid_[idx * 4u + 0u] = clampF(gas_[idx], 0.0f, kMaxPlume);
      gas_grid_[idx * 4u + 1u] = clampF(rising_[idx], 0.0f, kMaxPlume);
      gas_grid_[idx * 4u + 2u] = clampF(licking_[idx], 0.0f, kMaxPlume);
      gas_grid_[idx * 4u + 3u] = clampF(soot_[idx], 0.0f, 1.0f);
    }
  }
}

void PaperCombustion3DSolver::sheetSample() {
  const float matte_stiff = (cfg_.preset == PaperBurnPreset::CoatedPhotoPrint ||
                             cfg_.preset == PaperBurnPreset::WindFannedPhoto)
                                ? 0.45f
                                : 0.20f;
  for (int q = 0; q < static_cast<int>(sh_nearby_.size()); ++q) {
    const int k = sh_nearby_[static_cast<std::size_t>(q)];
    const int c = sh_cell_idx_[static_cast<std::size_t>(k)];
    sh_char_[k] = 1.0f - F_[static_cast<std::size_t>(c)];
    sh_heat_[k] = T_[static_cast<std::size_t>(c)];
    sh_solid_[k] = sh_member_[k] ? C_[static_cast<std::size_t>(c)] : 0.0f;
    // Paper stays stiff until well scorched (photo coat = matte_stiff, raw paper = 0.20)
    const float sc = clampF((S_[static_cast<std::size_t>(c)] - matte_stiff) / 0.50f, 0.0f, 1.0f);
    const float limp = sc * sc * (3.0f - 2.0f * sc);
    sh_soft_[k] = std::max(limp, std::min(sh_soft_[k], 1.0f));
  }
  // Let paper near the fire soften & dry/buckle within ~1.9 cm ahead of fire
  const float reach2 = static_cast<float>(kSoftReach * kSoftReach);
  for (int pass = 0; pass < 2; ++pass) {
    for (int q = 0; q < static_cast<int>(sh_nearby_.size()); ++q) {
      const int k = sh_nearby_[static_cast<std::size_t>(q)];
      const int ci = k % gx_;
      const float x = sh_pos_[static_cast<std::size_t>(k) * 4u + 0u];
      const float y = sh_pos_[static_cast<std::size_t>(k) * 4u + 1u];
      float best = sh_soft_[k];
      float warm = std::max(0.0f, sh_heat_[k] - 0.08f);
      // Look up local temperature & soften in a 4-neighbor radius
      auto check_nb = [&](int nb) {
        if (nb < 0 || nb >= n_sheet_) return;
        const float dx = sh_pos_[static_cast<std::size_t>(nb) * 4u + 0u] - x;
        const float dy = sh_pos_[static_cast<std::size_t>(nb) * 4u + 1u] - y;
        const float d2 = dx * dx + dy * dy;
        if (d2 >= reach2 * 3.6f) return;
        const float f = std::exp(-d2 / reach2);
        best = std::max(best, sh_soft_[nb] * f * 0.85f);
        warm = std::max(warm, std::max(0.0f, sh_heat_[nb] - 0.08f) * f);
      };
      if (ci >= 2) check_nb(k - 2);
      if (ci < gx_ - 2) check_nb(k + 2);
      if (k >= 2 * gx_) check_nb(k - 2 * gx_);
      if (k < n_sheet_ - 2 * gx_) check_nb(k + 2 * gx_);
      sh_soft_[k] = clampF(std::max(best, sh_soft_[k] * 0.5f + 0.5f * best), 0.0f, 1.0f);
      sh_warmth_[k] = clampF(warm, 0.0f, 1.0f);
    }
  }
  // Compute away direction (from sound paper inward toward hole) & curl sign using D gradient
  for (int q = 0; q < static_cast<int>(sh_nearby_.size()); ++q) {
    const int k = sh_nearby_[static_cast<std::size_t>(q)];
    const int c = sh_cell_idx_[static_cast<std::size_t>(k)];
    const int i = c % w_;
    const int j = c / w_;
    const int il = std::clamp(i - kBlock, 1, nx_), ir = std::clamp(i + kBlock, 1, nx_);
    const int jd = std::clamp(j - kBlock, 1, ny_), ju = std::clamp(j + kBlock, 1, ny_);
    const float gx_d = D_[idxB(ir, j)] - D_[idxB(il, j)];
    const float gy_d = D_[idxB(i, ju)] - D_[idxB(i, jd)];
    const float mag = std::hypot(gx_d, gy_d);
    if (mag > 0.015f) {
      // grad(D) points from hole to sound paper; away from sound paper -> -grad(D)
      sh_away_x_[k] = -gx_d / mag;
      sh_away_y_[k] = -gy_d / mag;
    } else {
      sh_away_x_[k] = 0.0f;
      sh_away_y_[k] = 0.0f;
    }
    const float cur = sh_char_[k];
    const float temp_curl = std::max(0.0f, sh_temper_[k]);
    const float curl_scale = (cfg_.preset == PaperBurnPreset::ThinTissueWisp) ? 2.6f : 1.85f;
    sh_curl_[k] = clampF(cur * cur * 0.85f + sh_warmth_[k] * 0.08f, 0.0f, 0.45f) * curl_scale * 0.055f *
                  (cur > 0.18f ? temp_curl : 0.0f);
    // Dryness advances monotonically (never recovers) and drives buckling
    if (sh_warmth_[k] > 0.02f) {
      const float dr = sh_dry_[k] + (sh_warmth_[k] - sh_dry_[k]) * std::min(1.0f, 2.2f * sh_warmth_[k]);
      sh_dry_[k] = clampF(dr, 0.0f, 1.0f);
    }
  }
}

void PaperCombustion3DSolver::sheetBuckle(double dt) {
  // Drying side contracts toward front, lifting/blistering the edge ahead of fire.
  (void)dt;
  for (int k : sh_nearby_) {
    const float d = sh_dry_[k];
    if (d < 0.04f) continue;
    const float lift = static_cast<float>(kBuckleH) * d * sh_ripple_[k] * 0.55f;
    sh_rest_[static_cast<std::size_t>(k) * 3u + 2u] = sh_shape_[static_cast<std::size_t>(k) * 3u + 2u] + lift;
    sh_rest_[static_cast<std::size_t>(k) * 3u + 0u] = sh_shape_[static_cast<std::size_t>(k) * 3u + 0u] * (1.0f - 0.025f * d);
    sh_rest_[static_cast<std::size_t>(k) * 3u + 1u] = sh_shape_[static_cast<std::size_t>(k) * 3u + 1u] * (1.0f - 0.025f * d);
  }
}

void PaperCombustion3DSolver::sheetTear() {
  const float tear_stretch = 1.70f;
  for (int l = 0; l < n_links_; ++l) {
    if (!sh_whole_[l]) continue;
    const int i = sh_a_[static_cast<std::size_t>(l)];
    const int j = sh_b_[static_cast<std::size_t>(l)];
    if (!sh_member_[static_cast<std::size_t>(i)] || !sh_member_[static_cast<std::size_t>(j)]) {
      sh_whole_[static_cast<std::size_t>(l)] = 0u;
      continue;
    }
    if (sh_soft_[static_cast<std::size_t>(i)] < 0.5f && sh_soft_[static_cast<std::size_t>(j)] < 0.5f) continue;
    // Sample solid along link midpoint
    const int ci = sh_cell_idx_[static_cast<std::size_t>(i)];
    const int cj = sh_cell_idx_[static_cast<std::size_t>(j)];
    const float cmin = std::min(C_[static_cast<std::size_t>(ci)], C_[static_cast<std::size_t>(cj)]);
    if (cmin < 0.10f) {
      sh_whole_[static_cast<std::size_t>(l)] = 0u;
      continue;
    }
    if (!sh_structural_[static_cast<std::size_t>(l)] ||
        (sh_char_[static_cast<std::size_t>(i)] + sh_char_[static_cast<std::size_t>(j)] < 1.5f)) {
      continue;
    }
    const float dx = sh_pos_[static_cast<std::size_t>(i) * 4u + 0u] - sh_pos_[static_cast<std::size_t>(j) * 4u + 0u];
    const float dy = sh_pos_[static_cast<std::size_t>(i) * 4u + 1u] - sh_pos_[static_cast<std::size_t>(j) * 4u + 1u];
    const float dz = sh_pos_[static_cast<std::size_t>(i) * 4u + 2u] - sh_pos_[static_cast<std::size_t>(j) * 4u + 2u];
    const float stretch = std::sqrt(dx * dx + dy * dy + dz * dz) / std::max(1e-5f, sh_length_[static_cast<std::size_t>(l)]);
    if (stretch < tear_stretch) continue;
    sh_whole_[static_cast<std::size_t>(l)] = 0u;
    // Cut paper field along the torn link
    const float mx = 0.5f * (sh_shape_[static_cast<std::size_t>(i) * 3u + 0u] + sh_shape_[static_cast<std::size_t>(j) * 3u + 0u]);
    const float my = 0.5f * (sh_shape_[static_cast<std::size_t>(i) * 3u + 1u] + sh_shape_[static_cast<std::size_t>(j) * 3u + 1u]);
    const float hx = (sh_shape_[static_cast<std::size_t>(j) * 3u + 1u] - sh_shape_[static_cast<std::size_t>(i) * 3u + 1u]) * 0.55f;
    const float hy = (sh_shape_[static_cast<std::size_t>(i) * 3u + 0u] - sh_shape_[static_cast<std::size_t>(j) * 3u + 0u]) * 0.55f;
    cutPaper(mx - hx, my - hy, mx + hx, my + hy);
  }
}

void PaperCombustion3DSolver::sheetFindNormals() {
  for (int j = 0; j < gy_; ++j) {
    for (int i = 0; i < gx_; ++i) {
      const int k = j * gx_ + i;
      const int kl = (i > 0) ? (k - 1) : k;
      const int kr = (i < gx_ - 1) ? (k + 1) : k;
      const int kd = (j > 0) ? (k - gx_) : k;
      const int ku = (j < gy_ - 1) ? (k + gx_) : k;
      const float ax = sh_pos_[static_cast<std::size_t>(kr) * 4u + 0u] - sh_pos_[static_cast<std::size_t>(kl) * 4u + 0u];
      const float ay = sh_pos_[static_cast<std::size_t>(kr) * 4u + 1u] - sh_pos_[static_cast<std::size_t>(kl) * 4u + 1u];
      const float az = sh_pos_[static_cast<std::size_t>(kr) * 4u + 2u] - sh_pos_[static_cast<std::size_t>(kl) * 4u + 2u];
      const float bx = sh_pos_[static_cast<std::size_t>(ku) * 4u + 0u] - sh_pos_[static_cast<std::size_t>(kd) * 4u + 0u];
      const float by = sh_pos_[static_cast<std::size_t>(ku) * 4u + 1u] - sh_pos_[static_cast<std::size_t>(kd) * 4u + 1u];
      const float bz = sh_pos_[static_cast<std::size_t>(ku) * 4u + 2u] - sh_pos_[static_cast<std::size_t>(kd) * 4u + 2u];
      float nx = ay * bz - az * by;
      float ny = az * bx - ax * bz;
      float nz = ax * by - ay * bx;
      const float nl = std::sqrt(nx * nx + ny * ny + nz * nz);
      if (nl > 1e-7f) {
        const float inv = 1.0f / nl;
        sh_normal_[static_cast<std::size_t>(k) * 3u + 0u] = nx * inv;
        sh_normal_[static_cast<std::size_t>(k) * 3u + 1u] = ny * inv;
        sh_normal_[static_cast<std::size_t>(k) * 3u + 2u] = nz * inv;
      } else {
        sh_normal_[static_cast<std::size_t>(k) * 3u + 0u] = 0.0f;
        sh_normal_[static_cast<std::size_t>(k) * 3u + 1u] = 0.0f;
        sh_normal_[static_cast<std::size_t>(k) * 3u + 2u] = 1.0f;
      }
    }
  }
}

void PaperCombustion3DSolver::stepSheet(double dt_s) {
  const float dt = static_cast<float>(dt_s);
  if (dt <= 0.0f) return;
  sheet_time_ += dt;

  // Build list of nearby sheet particles (within ~3.5 cm of active burn box)
  sh_nearby_.clear();
  if (x0_ <= x1_) {
    const float min_x = static_cast<float>(x0_ * kCellCm - cfg_.half_width_cm - 3.8);
    const float max_x = static_cast<float>(x1_ * kCellCm - cfg_.half_width_cm + 3.8);
    const float min_y = static_cast<float>(y0_ * kCellCm - cfg_.half_height_cm - 3.8);
    const float max_y = static_cast<float>(y1_ * kCellCm - cfg_.half_height_cm + 3.8);
    auto msdf_box = [&](float x, float y) -> float {
      const float dx = std::max(min_x - x, std::max(0.0f, x - max_x));
      const float dy = std::max(min_y - y, std::max(0.0f, y - max_y));
      return std::hypot(dx, dy);
    };
    for (int k = 0; k < n_sheet_; ++k) {
      if (!sh_member_[k]) continue;
      const float x = sh_shape_[static_cast<std::size_t>(k) * 3u + 0u];
      const float y = sh_shape_[static_cast<std::size_t>(k) * 3u + 1u];
      if (msdf_box(x, y) < 4.2f) sh_nearby_.push_back(k);
    }
  }

  sheetSample();
  // Advance buckling drying periodically
  sheet_undried_ += dt;
  sheet_dries_ = !sheet_dries_;
  if (sheet_dries_) {
    sheetBuckle(sheet_undried_);
    sheet_undried_ = 0.0f;
  }
  sheetTear();
  sheetFindNormals();

  const float h2 = dt * dt;
  const float keep = static_cast<float>(std::pow(kDrag, static_cast<double>(dt)));
  const float grav = static_cast<float>(cfg_.gravity_cm_s2 * cfg_.gravity_scale);
  sheet_motion_ = 0.0f;

  for (int k : sh_nearby_) {
    if (sh_soft_[k] < 0.02f) continue;
    const std::size_t p = static_cast<std::size_t>(k) * 4u;
    const std::size_t q = static_cast<std::size_t>(k) * 3u;
    const float ch = sh_char_[static_cast<std::size_t>(k)];
    const float ht = sh_heat_[static_cast<std::size_t>(k)];
    const float push = (ch > 0.05f)
                           ? 5.5f * ch * std::min(1.0f, ht + 0.18f) *
                                 (valueNoise2(sh_shape_[q] * 0.4 + 50.0, sh_shape_[q + 1u] * 0.4 - sheet_time_ * 0.8f, 77u))
                           : 0.0f;
    for (int c = 0; c < 3; ++c) {
      const float x = sh_pos_[p + static_cast<std::size_t>(c)];
      const float speed = clampF((x - sh_old_[q + static_cast<std::size_t>(c)]) * keep, -0.14f, 0.14f);
      sh_old_[q + static_cast<std::size_t>(c)] = x;
      const float force = (c == 1 ? -grav * 0.92f : (c == 2 ? -grav * 0.18f : 0.0f)) *
                              (0.35f + 0.65f * (1.0f - ch)) +
                          sh_normal_[q + static_cast<std::size_t>(c)] * push;
      sh_pos_[p + static_cast<std::size_t>(c)] = x + speed + force * h2;
      sheet_motion_ = std::max(sheet_motion_, std::abs(speed));
    }
  }

  sheetGather();

  // Copy into work buffer for 7 PBD iterations (links, curl, rest hold, and spatial-hash self-collision)
  std::memcpy(sh_work_.data(), sh_pos_.data(), sh_pos_.size() * sizeof(float));
  for (int it = 0; it < kPbdIters; ++it) {
    sheetSolveLinks();
    sheetSolveCurl();
    sheetSolveHold();
    sheetSolveTouching();
  }
  // Copy back & clamp extreme velocities
  for (int k : sh_nearby_) {
    const std::size_t p = static_cast<std::size_t>(k) * 4u;
    const std::size_t q = static_cast<std::size_t>(k) * 3u;
    const float nx_p = clampF(sh_work_[p], static_cast<float>(-cfg_.half_width_cm - 1.5), static_cast<float>(cfg_.half_width_cm + 1.5));
    const float ny_p = clampF(sh_work_[p + 1u], static_cast<float>(-cfg_.half_height_cm - 1.5), static_cast<float>(cfg_.half_height_cm + 2.5));
    const float nz_p = clampF(sh_work_[p + 2u], -2.2f, 2.8f);
    if (sh_soft_[k] >= 0.02f) {
      sh_old_[q + 0u] = sh_pos_[p + 0u];
      sh_old_[q + 1u] = sh_pos_[p + 1u];
      sh_old_[q + 2u] = sh_pos_[p + 2u];
      sh_pos_[p + 0u] = nx_p;
      sh_pos_[p + 1u] = ny_p;
      sh_pos_[p + 2u] = nz_p;
    }
  }
  sheetFindNormals();
  // Refresh self-shadow incrementally (1/3 per step)
  if (!sh_nearby_.empty()) {
    const int n_near = static_cast<int>(sh_nearby_.size());
    const int chunk = std::max(1, n_near / 3);
    for (int ci = 0; ci < chunk; ++ci) {
      const int idx = (sh_shade_cursor_ + ci) % n_near;
      const int k = sh_nearby_[static_cast<std::size_t>(idx)];
      const int i = k % gx_, j = k / gx_;
      float occ = 1.0f;
      if (j > 1 && j < gy_ - 2 && i > 1 && i < gx_ - 2) {
        const float zc = sh_pos_[static_cast<std::size_t>(k) * 4u + 2u];
        for (int dj = -2; dj <= 2; ++dj) {
          for (int di = -2; di <= 2; ++di) {
            if (di == 0 && dj == 0) continue;
            const int kn = (j + dj) * gx_ + (i + di);
            const float zn = sh_pos_[static_cast<std::size_t>(kn) * 4u + 2u];
            if (zn > zc + 0.15f) {
              const float d2 = static_cast<float>(di * di + dj * dj);
              occ -= 0.10f / std::max(1.0f, d2);
            }
          }
        }
      }
      occ = clampF(occ, 0.35f, 1.0f);
      sh_shade_bytes_[static_cast<std::size_t>(k)] = static_cast<std::uint8_t>(occ * 255.0f + 0.5f);
    }
    sh_shade_cursor_ = (sh_shade_cursor_ + chunk) % n_near;
  }
}

void PaperCombustion3DSolver::sheetGather() {
  // Build compact list of active burning/soft links (avoids scanning all ~9000 links every PBD iter).
  sh_link_cur_.clear();
  sh_whole_cur_.assign(n_links_, 0u);
  auto push_l = [&](int l) {
    if (l >= 0 && l < n_links_ && sh_whole_[static_cast<std::size_t>(l)] &&
        !sh_whole_cur_[static_cast<std::size_t>(l)]) {
      sh_whole_cur_[static_cast<std::size_t>(l)] = 1u;
      sh_link_cur_.push_back(l);
    }
  };
  for (int k : sh_nearby_) {
    if (sh_soft_[k] < 0.02f) continue;
    const int i = k % gx_;
    const int j = k / gx_;
    if (i + 1 < gx_) push_l(sh_right_[k]);
    if (j + 1 < gy_) push_l(sh_up_[k]);
    if (i > 0 && j + 1 < gy_) push_l(sh_up_[k - 1]);
    if (j > 0 && i + 1 < gx_) push_l(sh_right_[k - gx_]);
    if (i + 1 < gx_ && j + 1 < gy_) push_l(sh_rise_[k]);
    if (i > 0 && j > 0) push_l(sh_fall_[k]);
  }
}

void PaperCombustion3DSolver::sheetSolveLinks() {
  auto& work = sh_work_;
  // 1. Distance stretch constraints with thermal char shrinkage (SHRINK=0.07)
  for (int l : sh_link_cur_) {
    const int i = sh_a_[static_cast<std::size_t>(l)];
    const int j = sh_b_[static_cast<std::size_t>(l)];
    if (!sh_member_[static_cast<std::size_t>(i)] || !sh_member_[static_cast<std::size_t>(j)]) {
      sh_whole_[static_cast<std::size_t>(l)] = 0u;
      continue;
    }
    if (sh_soft_[static_cast<std::size_t>(i)] < 0.02f && sh_soft_[static_cast<std::size_t>(j)] < 0.02f) continue;
    const float si = sh_soft_[static_cast<std::size_t>(i)];
    const float sj = sh_soft_[static_cast<std::size_t>(j)];
    const bool struct_l = sh_structural_[static_cast<std::size_t>(l)] != 0u;
    // Shear links are softer (0.14x) so paper can roll & fold without locking rigid
    const float stiff = struct_l ? 0.85f : 0.14f;
    // Only apply thermal char shrinkage when BOTH endpoints are charred (prevents pull spikes at burning edge)
    const float both_char = (sh_char_[static_cast<std::size_t>(i)] > 0.25f && sh_char_[static_cast<std::size_t>(j)] > 0.25f)
                                ? (sh_char_[static_cast<std::size_t>(i)] + sh_char_[static_cast<std::size_t>(j)])
                                : 0.0f;
    const float target = sh_length_[static_cast<std::size_t>(l)] *
                         (1.0f - static_cast<float>(kShrink) * 0.5f * both_char);
    const std::size_t pi = static_cast<std::size_t>(i) * 4u;
    const std::size_t pj = static_cast<std::size_t>(j) * 4u;
    const float dx = work[pj + 0u] - work[pi + 0u];
    const float dy = work[pj + 1u] - work[pi + 1u];
    const float dz = work[pj + 2u] - work[pi + 2u];
    const float dist = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (dist < 1e-6f) continue;
    const float diff = clampF((dist - target) / dist * stiff, -0.22f, 0.22f);
    // Char becomes very elastic/limp; stiffness scales with (1 - 0.85*char)
    const float wi = (1.0f - 0.15f * si) * (1.0f - 0.65f * sh_char_[static_cast<std::size_t>(i)]);
    const float wj = (1.0f - 0.15f * sj) * (1.0f - 0.65f * sh_char_[static_cast<std::size_t>(j)]);
    const float ws = wi + wj;
    if (ws < 1e-4f) continue;
    const float cxi = (wi / ws) * diff, cxj = -(wj / ws) * diff;
    work[pi + 0u] += dx * cxi; work[pi + 1u] += dy * cxi; work[pi + 2u] += dz * cxi;
    work[pj + 0u] += dx * cxj; work[pj + 1u] += dy * cxj; work[pj + 2u] += dz * cxj;
  }
}

void PaperCombustion3DSolver::sheetSolveCurl() {
  // Gentle out-of-plane (+Z) thermal curl toward viewer around charred regions (stable, no normal flips!)
  auto& work = sh_work_;
  for (int k : sh_nearby_) {
    if (sh_soft_[k] < 0.08f) continue;
    const float c = std::min(0.16f, sh_curl_[k]);
    if (c <= 0.002f) continue;
    const int i = k % gx_;
    const int j = k / gx_;
    const std::size_t pk = static_cast<std::size_t>(k) * 4u;
    const float hw_c = sh_char_[k];
    auto do_arch = [&](int ia, int ib, float spacing) {
      if (ia < 0 || ib < 0 || ia >= n_sheet_ || ib >= n_sheet_) return;
      const std::size_t pa = static_cast<std::size_t>(ia) * 4u;
      const std::size_t pb = static_cast<std::size_t>(ib) * 4u;
      const float mx = 0.5f * (work[pa + 0u] + work[pb + 0u]);
      const float my = 0.5f * (work[pa + 1u] + work[pb + 1u]);
      const float mz = 0.5f * (work[pa + 2u] + work[pb + 2u]);
      const float lift = 0.22f * c * spacing * spacing;
      const float tx = mx;
      const float ty = my;
      const float tz = mz + lift;
      const float w = 0.35f * (1.0f - 0.45f * hw_c);
      work[pk + 0u] += clampF(tx - work[pk + 0u], -0.04f, 0.04f) * w;
      work[pk + 1u] += clampF(ty - work[pk + 1u], -0.04f, 0.04f) * w;
      work[pk + 2u] += clampF(tz - work[pk + 2u], -0.03f, 0.03f) * w;
    };
    if (i > 0 && i < gx_ - 1) do_arch(k - 1, k + 1, dx_sh_);
    if (j > 0 && j < gy_ - 1) do_arch(k - gx_, k + gx_, dy_sh_);
  }
}

void PaperCombustion3DSolver::sheetSolveHold() {
  // Sound/unscorched particles softly hold toward rest shape
  auto& work = sh_work_;
  for (int k : sh_nearby_) {
    const float hold = 1.0f - sh_soft_[static_cast<std::size_t>(k)];
    if (hold <= 0.002f) continue;
    const float w = hold * hold * hold * 0.75f;
    const std::size_t p = static_cast<std::size_t>(k) * 4u;
    const std::size_t q = static_cast<std::size_t>(k) * 3u;
    work[p + 0u] += (sh_rest_[q + 0u] - work[p + 0u]) * w;
    work[p + 1u] += (sh_rest_[q + 1u] - work[p + 1u]) * w;
    work[p + 2u] += (sh_rest_[q + 2u] - work[p + 2u]) * w;
  }
}

void PaperCombustion3DSolver::sheetFindTouching() {
  sheetSolveTouching();
}

void PaperCombustion3DSolver::sheetSolveTouching() {
  // Spatial-hash self-collision separation for curled flap particles (>3 cells apart on sheet)
  // operating directly on sh_work_ inside PBD iterations.
  auto& work = sh_work_;
  const float apart = static_cast<float>(kTopApart);
  const float reach = apart * 1.4f;
  const float inv_r = 1.0f / reach;
  const float reach2 = reach * reach;
  const int n_near = static_cast<int>(sh_nearby_.size());
  if (n_near < 16) return;

  static constexpr int kHashBits = 11;
  static constexpr int kHashMask = (1 << kHashBits) - 1;
  static constexpr int kHashSize = 1 << kHashBits;
  std::array<int, kHashSize> first{};
  first.fill(-1);
  std::vector<int> next(n_sheet_, -1);
  auto hash_cell = [](int a, int b, int c) noexcept -> int {
    return ((a * 73856093) ^ (b * 19349663) ^ (c * 83492791)) & kHashMask;
  };
  for (int idx = 0; idx < n_near; ++idx) {
    const int k = sh_nearby_[static_cast<std::size_t>(idx)];
    if (sh_soft_[k] < 0.30f || sh_solid_[k] < 0.1f) continue;
    const int bx = static_cast<int>(std::floor(work[static_cast<std::size_t>(k) * 4u + 0u] * inv_r));
    const int by = static_cast<int>(std::floor(work[static_cast<std::size_t>(k) * 4u + 1u] * inv_r));
    const int bz = static_cast<int>(std::floor(work[static_cast<std::size_t>(k) * 4u + 2u] * inv_r));
    const int h = hash_cell(bx, by, bz);
    next[static_cast<std::size_t>(k)] = first[static_cast<std::size_t>(h)];
    first[static_cast<std::size_t>(h)] = k;
  }
  for (int idx = 0; idx < n_near; ++idx) {
    const int k = sh_nearby_[static_cast<std::size_t>(idx)];
    if (sh_soft_[k] < 0.30f || sh_solid_[k] < 0.1f) continue;
    const std::size_t pk = static_cast<std::size_t>(k) * 4u;
    const float px = work[pk + 0u];
    const float py = work[pk + 1u];
    const float pz = work[pk + 2u];
    const int ki = k % gx_, kj = k / gx_;
    const int bx = static_cast<int>(std::floor(px * inv_r));
    const int by = static_cast<int>(std::floor(py * inv_r));
    const int bz = static_cast<int>(std::floor(pz * inv_r));
    for (int dz = -1; dz <= 1; ++dz) {
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
          const int h = hash_cell(bx + dx, by + dy, bz + dz);
          for (int m = first[static_cast<std::size_t>(h)]; m >= 0; m = next[static_cast<std::size_t>(m)]) {
            if (m >= k) continue;
            if (sh_soft_[m] < 0.30f) continue;
            const std::size_t pm = static_cast<std::size_t>(m) * 4u;
            const float mx = work[pm + 0u];
            const float my = work[pm + 1u];
            const float mz = work[pm + 2u];
            const float ex = mx - px, ey = my - py, ez = mz - pz;
            const float d2 = ex * ex + ey * ey + ez * ez;
            if (d2 >= reach2 || d2 < 1e-8f) continue;
            const int mi = m % gx_, mj = m / gx_;
            if (std::abs(mi - ki) < kBaside && std::abs(mj - kj) < kBaside) continue;
            const float d = std::sqrt(d2);
            const float push = std::min(0.012f, (apart - d) * 0.14f / d);
            work[pk + 0u] += ex * push;
            work[pk + 1u] += ey * push;
            work[pk + 2u] += ez * push;
            work[pm + 0u] -= ex * push;
            work[pm + 1u] -= ey * push;
            work[pm + 2u] -= ez * push;
          }
        }
      }
    }
  }
}

void PaperCombustion3DSolver::sheetShade() {
  // Compute approximate self-occlusion form factor (how much curled char shadows each vertex).
  // Uses height gradient & normal pointing away from viewer (+Z).
  if (sh_nearby_.empty()) {
    std::fill(sh_shade_bytes_.begin(), sh_shade_bytes_.end(), 255u);
    return;
  }
  const int k = sh_nearby_[static_cast<std::size_t>(sh_shade_cursor_ % sh_nearby_.size())];
  const int i = k % gx_, j = k / gx_;
  float occ = 1.0f;
  if (j > 1 && j < gy_ - 2 && i > 1 && i < gx_ - 2) {
    const float zc = sh_pos_[static_cast<std::size_t>(k) * 4u + 2u];
    for (int dj = -2; dj <= 2; ++dj) {
      for (int di = -2; di <= 2; ++di) {
        if (di == 0 && dj == 0) continue;
        const int kn = (j + dj) * gx_ + (i + di);
        const float zn = sh_pos_[static_cast<std::size_t>(kn) * 4u + 2u];
        if (zn > zc + 0.15f) {
          const float d2 = static_cast<float>(di * di + dj * dj);
          occ -= 0.10f / std::max(1.0f, d2);
        }
      }
    }
  }
  occ = clampF(occ, 0.35f, 1.0f);
  sh_shade_bytes_[static_cast<std::size_t>(k)] = static_cast<std::uint8_t>(occ * 255.0f + 0.5f);
}

void PaperCombustion3DSolver::sheetUploadParticles() {
  // Compute local stretch ratio for visual pull texture (PULL_RANGE=6 -> 1.0 maps to ~42/255)
  auto dist_at = [&](int a, int b) -> float {
    const std::size_t pa = static_cast<std::size_t>(a) * 4u;
    const std::size_t pb = static_cast<std::size_t>(b) * 4u;
    const float dx = sh_pos_[pa] - sh_pos_[pb];
    const float dy = sh_pos_[pa + 1u] - sh_pos_[pb + 1u];
    const float dz = sh_pos_[pa + 2u] - sh_pos_[pb + 2u];
    return std::sqrt(dx * dx + dy * dy + dz * dz);
  };
  float max_stretch = 1.0f;
  const int n = n_sheet_;
  sh_pull_bytes_.resize(static_cast<std::size_t>(n));
  if (sh_nearby_.empty()) {
    std::fill(sh_pull_bytes_.begin(), sh_pull_bytes_.end(), 0u);
    sum_.sheet_max_stretch = 1.0f;
    return;
  }
  for (int idx = 0; idx < static_cast<int>(sh_nearby_.size()); ++idx) {
    const int k = sh_nearby_[static_cast<std::size_t>(idx)];
    if (!sh_member_[k]) { sh_pull_bytes_[static_cast<std::size_t>(k)] = 0u; continue; }
    const int i = k % gx_, j = k / gx_;
    const int l = (i > 0) ? 1 : 0, r = (i < gx_ - 1) ? 1 : 0;
    const int d = (j > 0) ? 1 : 0, u = (j < gy_ - 1) ? 1 : 0;
    const float sx = ((l + r) > 0) ? (dist_at(k + r, k - l) / (static_cast<float>(l + r) * dx_sh_)) : 1.0f;
    const float sy = ((d + u) > 0) ? (dist_at(k + u * gx_, k - d * gx_) / (static_cast<float>(d + u) * dy_sh_)) : 1.0f;
    const float s = std::sqrt(0.5f * (sx * sx + sy * sy));
    max_stretch = std::max(max_stretch, s);
    const float p6 = clampF(s / 6.0f, 0.0f, 1.0f);
    sh_pull_bytes_[static_cast<std::size_t>(k)] = static_cast<std::uint8_t>(p6 * 255.0f + 0.5f);
  }
  sum_.sheet_max_stretch = max_stretch;
}

void PaperCombustion3DSolver::sheetDetectPieces(bool allow_detach) {
  if (!allow_detach) return;
  // Connected components of solid sheet via BFS
  static std::vector<std::uint8_t> vis;
  vis.assign(n_sheet_, 0u);
  std::vector<std::vector<int>> comps;
  comps.reserve(8);
  std::vector<int> q;
  q.reserve(n_sheet_);
  for (int start = 0; start < n_sheet_; ++start) {
    if (vis[static_cast<std::size_t>(start)] || sh_solid_[static_cast<std::size_t>(start)] < 0.1f) continue;
    q.clear();
    q.push_back(start);
    vis[static_cast<std::size_t>(start)] = 1u;
    std::size_t head = 0;
    while (head < q.size()) {
      const int k = q[head++];
      auto try_push = [&](int nb, int link) {
        if (nb < 0 || nb >= n_sheet_ || link < 0 || !sh_whole_[static_cast<std::size_t>(link)]) return;
        if (vis[static_cast<std::size_t>(nb)] || sh_solid_[static_cast<std::size_t>(nb)] < 0.1f) return;
        vis[static_cast<std::size_t>(nb)] = 1u;
        q.push_back(nb);
      };
      const int i = k % gx_, j = k / gx_;
      if (i > 0) try_push(k - 1, sh_right_[k - 1]);
      if (i < gx_ - 1) try_push(k + 1, sh_right_[k]);
      if (j > 0) try_push(k - gx_, sh_up_[k - gx_]);
      if (j < gy_ - 1) try_push(k + gx_, sh_up_[k]);
    }
    comps.push_back(q);
  }
  if (comps.size() < 2) return;
  // Keep largest component on the main sheet; detach any smaller island cleanly
  std::sort(comps.begin(), comps.end(), [](const auto& a, const auto& b) { return a.size() > b.size(); });
  const int new_body_id = static_cast<int>(flakes_.size()) + 1;
  if (comps[0].size() >= 24) {
    std::vector<std::uint8_t> keep_mask(n_sheet_, 0u);
    for (int k : comps[0]) keep_mask[static_cast<std::size_t>(k)] = 1u;
    for (int k = 0; k < n_sheet_; ++k) {
      if (!keep_mask[static_cast<std::size_t>(k)] && sh_member_[static_cast<std::size_t>(k)]) {
        sh_body_id_[static_cast<std::size_t>(k)] = static_cast<std::uint8_t>(new_body_id & 0xFF);
        sh_member_[static_cast<std::size_t>(k)] = 0u;
      }
    }
    // Break any PBD link touching a detached particle so spikes/catapults cannot form!
    for (int l = 0; l < n_links_; ++l) {
      if (!sh_whole_[static_cast<std::size_t>(l)]) continue;
      const int a = sh_a_[static_cast<std::size_t>(l)];
      const int b = sh_b_[static_cast<std::size_t>(l)];
      if (!sh_member_[static_cast<std::size_t>(a)] || !sh_member_[static_cast<std::size_t>(b)]) {
        sh_whole_[static_cast<std::size_t>(l)] = 0u;
      }
    }
  }
  // Spawn a flake for detached pieces of size >= 10 particles (keep up to 6 active flakes)
  int added = 0;
  for (std::size_t ci = 0; ci < comps.size(); ++ci) {
    const bool is_main = (ci == 0 && comps[0].size() >= 24);
    if (is_main) continue;
    if (comps[ci].size() < 10) continue;
    if (added >= 6) continue;
    // Compute centroid
    float cx = 0, cy = 0, cz = 0;
    for (int k : comps[ci]) {
      cx += sh_pos_[static_cast<std::size_t>(k) * 4u + 0u];
      cy += sh_pos_[static_cast<std::size_t>(k) * 4u + 1u];
      cz += sh_pos_[static_cast<std::size_t>(k) * 4u + 2u];
    }
    const float inv_n = 1.0f / static_cast<float>(comps[ci].size());
    cx *= inv_n; cy *= inv_n; cz *= inv_n;
    FlakeBody fb{};
    fb.id = next_flake_id_++;
    fb.px = cx; fb.py = cy; fb.pz = cz;
    fb.vx = (rand01() - 0.5f) * 3.0f;
    fb.vy = 2.5f + rand01() * 3.5f;
    fb.vz = (rand01() - 0.5f) * 2.0f;
    fb.wx = (rand01() - 0.5f) * 2.5f;
    fb.wy = (rand01() - 0.5f) * 2.5f;
    fb.wz = (rand01() - 0.5f) * 2.5f;
    fb.wind_x = static_cast<float>(cfg_.ambient_draft_cm_s) * (0.6f + 0.6f * rand01());
    fb.fall = 14.0f + 6.0f * rand01();
    fb.die = 1.4f + 1.2f * rand01();
    fb.age = 0.0f;
    fb.alive = true;
    const int fi = static_cast<int>(flakes_.size());
    flakes_.push_back(fb);
    // Tag particles in comp with this flake's body id
    for (int k : comps[ci]) {
      sh_body_id_[static_cast<std::size_t>(k)] = static_cast<std::uint8_t>((fi + 1) & 0xFF);
      sh_member_[static_cast<std::size_t>(k)] = 0u;
    }
    ++added;
  }
  if (added > 0) rebuildFlakeMeshes();
}

void PaperCombustion3DSolver::rebuildFlakeMeshes() {
  flake_local_pos_.clear();
  flake_local_rest_.clear();
  flake_local_normal_.clear();
  flake_local_char_.clear();
  flake_local_solid_.clear();
  flake_indices_.clear();
  flake_poses_.clear();
  body_to_flake_slot_.clear();
  std::vector<int> local_idx(static_cast<std::size_t>(n_sheet_), -1);
  for (std::size_t fi = 0; fi < flakes_.size(); ++fi) {
    const auto& fb = flakes_[fi];
    if (!fb.alive) continue;
    PaperFlakePose pose{};
    pose.id = fb.id;
    pose.alive = true;
    pose.vertex_offset = static_cast<int>(flake_local_pos_.size() / 4u);
    int vcount = 0;
    const std::uint8_t tag = static_cast<std::uint8_t>((fi + 1) & 0xFF);
    std::fill(local_idx.begin(), local_idx.end(), -1);
    for (int j = 0; j < gy_; ++j) {
      for (int i = 0; i < gx_; ++i) {
        const int k = j * gx_ + i;
        if (sh_body_id_[static_cast<std::size_t>(k)] != tag) continue;
        local_idx[static_cast<std::size_t>(k)] = pose.vertex_offset + vcount;
        flake_local_pos_.push_back(sh_pos_[static_cast<std::size_t>(k) * 4u + 0u] - fb.px);
        flake_local_pos_.push_back(sh_pos_[static_cast<std::size_t>(k) * 4u + 1u] - fb.py);
        flake_local_pos_.push_back(sh_pos_[static_cast<std::size_t>(k) * 4u + 2u] - fb.pz);
        flake_local_pos_.push_back(sh_pos_[static_cast<std::size_t>(k) * 4u + 3u]);
        flake_local_rest_.push_back(sh_rest_[static_cast<std::size_t>(k) * 3u + 0u] - fb.px);
        flake_local_rest_.push_back(sh_rest_[static_cast<std::size_t>(k) * 3u + 1u] - fb.py);
        flake_local_rest_.push_back(sh_rest_[static_cast<std::size_t>(k) * 3u + 2u] - fb.pz);
        flake_local_normal_.push_back(sh_normal_[static_cast<std::size_t>(k) * 3u + 0u]);
        flake_local_normal_.push_back(sh_normal_[static_cast<std::size_t>(k) * 3u + 1u]);
        flake_local_normal_.push_back(sh_normal_[static_cast<std::size_t>(k) * 3u + 2u]);
        flake_local_char_.push_back(static_cast<std::uint8_t>(clampF(sh_char_[static_cast<std::size_t>(k)], 0.0f, 1.0f) * 255.0f));
        flake_local_solid_.push_back(static_cast<std::uint8_t>(clampF(sh_solid_[static_cast<std::size_t>(k)], 0.0f, 1.0f) * 255.0f));
        ++vcount;
      }
    }
    // Emit proper 2D quad triangles where all 4 neighbors belong to this flake.
    pose.index_offset = static_cast<int>(flake_indices_.size());
    int tcount = 0;
    for (int j = 0; j + 1 < gy_; ++j) {
      for (int i = 0; i + 1 < gx_; ++i) {
        const int k00 = j * gx_ + i;
        const int k10 = k00 + 1;
        const int k01 = k00 + gx_;
        const int k11 = k01 + 1;
        const int v00 = local_idx[static_cast<std::size_t>(k00)];
        const int v10 = local_idx[static_cast<std::size_t>(k10)];
        const int v01 = local_idx[static_cast<std::size_t>(k01)];
        const int v11 = local_idx[static_cast<std::size_t>(k11)];
        if (v00 < 0 || v10 < 0 || v01 < 0 || v11 < 0) continue;
        flake_indices_.push_back(static_cast<std::uint32_t>(v00));
        flake_indices_.push_back(static_cast<std::uint32_t>(v10));
        flake_indices_.push_back(static_cast<std::uint32_t>(v11));
        flake_indices_.push_back(static_cast<std::uint32_t>(v00));
        flake_indices_.push_back(static_cast<std::uint32_t>(v11));
        flake_indices_.push_back(static_cast<std::uint32_t>(v01));
        tcount += 2;
      }
    }
    pose.index_count = static_cast<int>(flake_indices_.size()) - pose.index_offset;
    pose.vertex_count = vcount;
    pose.triangle_count = tcount;
    pose.member_count = vcount;
    pose.ash = fb.ash;
    pose.age = fb.age;
    pose.smoulder = fb.smoulder;
    pose.cx = fb.px; pose.cy = fb.py; pose.cz = fb.pz;
    pose.qx = fb.qx; pose.qy = fb.qy; pose.qz = fb.qz; pose.qw = fb.qw;
    if (vcount > 0) flake_poses_.push_back(pose);
  }
}

void PaperCombustion3DSolver::spawnSpeck(float x, float y, float z, bool ember) {
  for (int tries = 0; tries < 8; ++tries) {
    const int idx = speck_cursor_++ % kMaxSpecks;
    if (specs_[static_cast<std::size_t>(idx)].alive) continue;
    auto& s = specs_[static_cast<std::size_t>(idx)];
    s = Spec{};
    s.x = x + (rand01() - 0.5f) * 0.8f;
    s.y = y + rand01() * 0.5f;
    s.z = z + (rand01() - 0.5f) * 0.25f;
    s.vx = static_cast<float>(cfg_.ambient_draft_cm_s) * 0.7f + (rand01() - 0.5f) * 3.0f;
    s.vy = 6.0f + rand01() * 14.0f;
    s.vz = (rand01() - 0.5f) * 2.0f;
    s.age = 0.0f;
    s.max_age = (ember ? 1.0f + 1.6f * rand01() : 2.4f + 2.4f * rand01());
    s.size = (ember ? 0.065f + 0.07f * rand01() : 0.045f + 0.06f * rand01());
    s.ember = ember ? 1.0f : 0.0f;
    s.pale = rand01() < 0.38f;
    s.alive = true;
    return;
  }
}

void PaperCombustion3DSolver::stepSpecks(float dt, float studio) {
  // Fire draught pulls air upward over active flames
  const PaperFireBlock* best = nullptr;
  for (const auto& b : fire_blocks_) {
    if (b.power > 0.004f && (!best || b.power > best->power)) best = &b;
  }
  const float fx = best ? best->x_cm : 0.0f;
  const float fy = best ? best->y_cm : 0.0f;
  const float wind = static_cast<float>(cfg_.ambient_draft_cm_s);
  for (auto& s : specs_) {
    if (!s.alive) continue;
    s.age += dt;
    if (s.age >= s.max_age) { s.alive = false; continue; }
    const float drift = s.age * 1.6f;
    const float air = best ? best->power * 55.0f / (1.0f + (s.x - fx) * (s.x - fx) + (s.y - fy) * (s.y - fy)) : 0.0f;
    const float pull = std::min(1.0f, dt * (s.ember > 0.5f ? 3.5f : 5.0f));
    s.vx += (wind + 12.0f * valueNoise2(drift, 1.3f, 77u) - s.vx) * pull;
    s.vy += (air * 1.1f - (s.ember > 0.5f ? 30.0f : 52.0f) + 8.0f * valueNoise2(drift, 2.7f, 77u) - s.vy) * pull;
    s.vz += (14.0f * valueNoise2(drift, 4.1f, 77u) - s.vz) * pull;
    s.x += s.vx * dt;
    s.y += s.vy * dt;
    s.z += s.vz * dt;
  }
  // Populate live PaperSpeck list
  int alive_e = 0, alive_a = 0;
  for (int i = 0; i < kMaxSpecks; ++i) {
    const auto& s = specs_[static_cast<std::size_t>(i)];
    auto& out = specks_[static_cast<std::size_t>(i)];
    if (!s.alive) { out = {}; continue; }
    const float t = s.age / std::max(0.01f, s.max_age);
    out.alive = true;
    out.x = s.x; out.y = s.y; out.z = s.z;
    out.vx = s.vx; out.vy = s.vy; out.vz = s.vz;
    if (s.ember > 0.5f) {
      ++alive_e;
      const float glow = std::pow(1.0f - t, 1.5f) * 3.8f * (0.85f + 0.25f * valueNoise2(t * 3.0f, i * 0.3f, 19u));
      out.r = glow; out.g = glow * (0.38f - 0.24f * t); out.b = glow * 0.05f;
      out.ember = 1.0f;
    } else {
      ++alive_a;
      const float lit = (0.28f * studio + 0.10f * std::min(8.0f, flaming_ * 0.25f)) * (s.pale ? 1.85f : 1.0f);
      out.r = lit; out.g = lit * (s.pale ? 0.96f : 0.85f); out.b = lit * (s.pale ? 0.92f : 0.72f);
      out.ember = 0.0f;
    }
    out.size_scale = s.pale ? 1.0f : 0.68f;
  }
  sum_.active_embers = alive_e;
  sum_.active_ash = alive_a;
}

void PaperCombustion3DSolver::stepWisps(float dt) {
  wisp_time_ += dt;
  // Find smoldering glowing cells
  auto is_smoulder = [&](int k) -> bool {
    if (k < 0 || k >= w_ * (ny_ + 2)) return false;
    return C_[static_cast<std::size_t>(k)] >= 0.30f && F_[static_cast<std::size_t>(k)] <= 0.40f &&
           T_[static_cast<std::size_t>(k)] >= 0.16f && D_[static_cast<std::size_t>(k)] >= 0.12f;
  };
  // Light a new wisp if none feeding and paper is hot
  if (x0_ <= x1_) {
    bool any_feed = false;
    for (const auto& w : wisps_) if (w.alive && w.feeding) { any_feed = true; break; }
    if (!any_feed) {
      for (int t = 0; t < 24; ++t) {
        const int i = std::clamp(bx0_ + static_cast<int>(rand01() * static_cast<float>(std::max(1, bx1_ - bx0_))), 1, nx_);
        const int j = std::clamp(by0_ + static_cast<int>(rand01() * static_cast<float>(std::max(1, by1_ - by0_))), 1, ny_);
        const int k = static_cast<int>(idxB(i, j));
        if (!is_smoulder(k)) continue;
        const int pj = std::clamp((j - 1) / kBlock, 0, ph_ - 1);
        const int pi = std::clamp((i - 1) / kBlock + 1, 0, pw_ - 1);
        if (rising_[static_cast<std::size_t>(pj) * pw_ + pi] > 1.65f) continue;
        for (auto& w : wisps_) {
          if (w.alive) continue;
          const float xc = cellX(i), yc = cellY(j);
          w.alive = true;
          w.feeding = true;
          w.begun = false;
          w.cell_k = k;
          w.x = xc; w.y = yc;
          w.along_x = 1.0f; w.along_y = 0.0f;
          w.age = 0.0f;
          w.stop = 2.8f + 4.0f * rand01();
          w.owed = 0.0f;
          w.strength = 0.0f;
          w.most = 0.48f + 0.55f * rand01();
          break;
        }
        break;
      }
    }
  }

  const float wind = static_cast<float>(cfg_.ambient_draft_cm_s);
  const float lean = static_cast<float>(cfg_.wind_leven);
  wisp_living_ = 0;
  float max_h = 0.0f;
  std::fill(wisp_look_.begin(), wisp_look_.end(), 0.0f);

  for (int n = 0; n < kMaxWisps; ++n) {
    auto& w = wisps_[static_cast<std::size_t>(n)];
    if (!w.alive) continue;
    ++wisp_living_;
    w.age += dt;
    if (w.feeding) {
      // Keep feeding while char is still smoldering nearby
      if (is_smoulder(w.cell_k) && w.age < w.stop) {
        const float ease = static_cast<float>(1.0 - std::exp(-dt * 5.0));
        const float tx = cellX(w.cell_k % w_), ty = cellY(w.cell_k / w_);
        w.x += (tx - w.x) * ease;
        w.y += (ty - w.y) * ease;
        w.strength += (w.most - w.strength) * std::min(1.0f, dt * 3.0f);
      } else {
        w.strength += (0.0f - w.strength) * std::min(1.0f, dt * 8.0f);
        if (w.strength < 0.03f) {
          w.feeding = false;
          w.left = kWispFade;
        }
      }
    } else {
      w.left -= dt;
      if (w.left <= 0.0f) {
        w.alive = false;
        continue;
      }
    }

    const int rows = kWispRows;
    const int across = kWispAcross;
    const std::size_t base = static_cast<std::size_t>(n) * kWispRows * kWispAcross;
    const std::size_t start = base * 3u;
    if (!w.begun) {
      for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < across; ++c) {
          const std::size_t a = start + static_cast<std::size_t>(r * across + c) * 3u;
          wisp_pos_[a + 0u] = w.x;
          wisp_pos_[a + 1u] = w.y + r * 0.18f;
          wisp_pos_[a + 2u] = 0.15f;
        }
      }
      w.begun = true;
    }
    // Shift rows upward and advect old smoke with 7-wave divergence-free turbulence + fire draught
    w.owed += dt;
    while (w.owed >= kWispEvery) {
      w.owed -= static_cast<float>(kWispEvery);
      std::memmove(&wisp_pos_[start + static_cast<std::size_t>(across) * 3u],
                   &wisp_pos_[start], static_cast<std::size_t>(kWispRows - 1) * across * 3u * sizeof(float));
      for (int c = 0; c < across; ++c) {
        const float off = (static_cast<float>(c) / static_cast<float>(across - 1) - 0.5f) * static_cast<float>(kWispWidth);
        const std::size_t a = start + static_cast<std::size_t>(c) * 3u;
        wisp_pos_[a + 0u] = w.x + w.along_x * off;
        wisp_pos_[a + 1u] = w.y + w.along_y * off;
        wisp_pos_[a + 2u] = 0.15f;
      }
    }
    const float pulse = 0.65f + 0.35f * std::sin(wisp_time_ * 5.6f);
    const float rise = (3.2f + 4.6f * std::min(1.0f, w.age / 0.45f)) * pulse;
    const float updraught = 6.0f * std::min(1.0f, fire_power_smooth_ * 0.35f) * std::exp(-(w.x * w.x) / 18.0f) * pulse;
    for (int r = 1; r < rows; ++r) {
      const float age_r = r * static_cast<float>(kWispEvery);
      const float spread = 0.28f * std::min(1.0f, age_r / 0.45f);
      const std::size_t a = start + static_cast<std::size_t>(r * across) * 3u;
      for (int c = 0; c < across; ++c) {
        const std::size_t q = a + static_cast<std::size_t>(c) * 3u;
        float px = wisp_pos_[q + 0u], py = wisp_pos_[q + 1u], pz = wisp_pos_[q + 2u];
        const float wx = 2.4f * valueNoise2(px * 0.35f, py * 0.35f - wisp_time_ * 2.2f, 33u);
        const float wy = 1.8f * valueNoise2(px * 0.35f + 11.0f, py * 0.35f - wisp_time_ * 1.9f, 44u);
        const float wz = 2.2f * valueNoise2(px * 0.35f + 23.0f, py * 0.35f - wisp_time_ * 2.1f, 55u);
        px += (wx + wind * 0.35f + lean * (rise + updraught) + (static_cast<float>(c) - 0.5f * (across - 1)) * spread) * dt;
        py += (rise + updraught + wy) * dt;
        pz += (wz + (pz - 0.15f) * 0.5f) * dt;
        wisp_pos_[q + 0u] = std::clamp(px, static_cast<float>(-cfg_.half_width_cm - 4.0), static_cast<float>(cfg_.half_width_cm + 4.0));
        wisp_pos_[q + 1u] = std::min(static_cast<float>(cfg_.half_height_cm) + 12.0f, py);
        wisp_pos_[q + 2u] = std::clamp(pz, -1.2f, 1.8f);
        const float h_cm = wisp_pos_[q + 1u] - static_cast<float>(-cfg_.half_height_cm);
        if (h_cm > max_h) max_h = h_cm;
      }
    }
    // Compute facing/along look vectors & lighting for each row
    for (int r = 0; r < rows; ++r) {
      const float age_01 = (r * static_cast<float>(kWispEvery) + w.owed) / (static_cast<float>(kWispRows) * static_cast<float>(kWispEvery));
      const int ru = std::min(r + 1, rows - 1);
      const int rd = std::max(r - 1, 0);
      const std::size_t row_a = start + static_cast<std::size_t>(r * across) * 3u;
      const std::size_t up_a = start + static_cast<std::size_t>(ru * across) * 3u;
      const std::size_t dn_a = start + static_cast<std::size_t>(rd * across) * 3u;
      const float end = std::max(0.0f, 1.0f - age_01) * (w.feeding ? 1.0f : std::max(0.0f, w.left / kWispFade));
      const float young = std::min(1.0f, 0.25f + static_cast<float>(r) / 4.0f);
      const float alpha_d = std::clamp(w.strength * end * std::sqrt(end) * young, 0.0f, 1.0f);
      for (int c = 0; c < across; ++c) {
        const std::size_t a = row_a + static_cast<std::size_t>(c) * 3u;
        const std::size_t a_l = (c > 0) ? (a - 3u) : a;
        const std::size_t a_r = (c + 1 < across) ? (a + 3u) : a;
        const float ax = wisp_pos_[a_r + 0u] - wisp_pos_[a_l + 0u];
        const float ay = wisp_pos_[a_r + 1u] - wisp_pos_[a_l + 1u];
        const float az = wisp_pos_[a_r + 2u] - wisp_pos_[a_l + 2u];
        const float bx = wisp_pos_[up_a + static_cast<std::size_t>(c) * 3u + 0u] - wisp_pos_[dn_a + static_cast<std::size_t>(c) * 3u + 0u];
        const float by = wisp_pos_[up_a + static_cast<std::size_t>(c) * 3u + 1u] - wisp_pos_[dn_a + static_cast<std::size_t>(c) * 3u + 1u];
        const float bz = wisp_pos_[up_a + static_cast<std::size_t>(c) * 3u + 2u] - wisp_pos_[dn_a + static_cast<std::size_t>(c) * 3u + 2u];
        const float nx = ay * bz - az * by;
        const float ny = az * bx - ax * bz;
        const float nz = ax * by - ay * bx;
        const float area = std::sqrt(nx * nx + ny * ny + nz * nz);
        const float thin = std::min(1.6f, static_cast<float>(kWispWidth) / static_cast<float>(across - 1) * 0.65f / std::max(area, 1e-4f));
        const float side = std::sin(3.14159265f * static_cast<float>(c) / static_cast<float>(across - 1));
        const float look_a = clampF(alpha_d * std::pow(std::min(1.0f, thin), 0.45f) * side, 0.0f, 1.0f);
        wisp_along_[a + 0u] = bx; wisp_along_[a + 1u] = by; wisp_along_[a + 2u] = bz;
        wisp_facing_[a + 0u] = nx; wisp_facing_[a + 1u] = ny; wisp_facing_[a + 2u] = nz;
        const std::size_t lq = (base + static_cast<std::size_t>(r * across + c)) * 4u;
        const float warm = std::min(1.0f, fire_power_smooth_ * 0.45f);
        wisp_look_[lq + 0u] = warm;
        wisp_look_[lq + 1u] = warm * 0.55f;
        wisp_look_[lq + 2u] = warm * 0.24f;
        wisp_look_[lq + 3u] = look_a;
      }
    }
  }
  sum_.active_wisps = wisp_living_;
  sum_.smoke_max_height_cm = max_h;
}

void PaperCombustion3DSolver::stepFlakes(float dt) {
  const float grav = static_cast<float>(cfg_.gravity_cm_s2 * cfg_.gravity_scale);
  int active = 0;
  for (std::size_t fi = 0; fi < flakes_.size(); ++fi) {
    auto& f = flakes_[fi];
    if (!f.alive) continue;
    // Remove smoke-less old flakes after several seconds
    if (f.age > 9.0f && f.py < -9.0f) { f.alive = false; continue; }
    ++active;
    f.age += dt;
    // Air drag + wind lift + gravity
    const float drag = std::exp(-dt * 2.2f);
    f.vx = f.wind_x + (f.vx - f.wind_x) * drag;
    f.vy += (-grav * 0.32f - f.vy * 1.6f) * dt;
    f.vz *= std::exp(-dt * 1.8f);
    f.px += f.vx * dt;
    f.py += f.vy * dt;
    f.pz += f.vz * dt;
    // Spin damping & quaternion integration
    f.wx *= std::exp(-dt * 0.9f);
    f.wy *= std::exp(-dt * 0.9f);
    f.wz *= std::exp(-dt * 0.9f);
    const float ang = std::sqrt(f.wx * f.wx + f.wy * f.wy + f.wz * f.wz) * dt;
    if (ang > 1e-5f) {
      const float inv_w = 1.0f / (ang / dt);
      const float s = std::sin(0.5f * ang);
      Quat dq{f.wx * inv_w * s, f.wy * inv_w * s, f.wz * inv_w * s, std::cos(0.5f * ang)};
      Quat cur{f.qx, f.qy, f.qz, f.qw};
      cur = quatMul(dq, cur);
      quatNormalize(cur);
      f.qx = cur.x; f.qy = cur.y; f.qz = cur.z; f.qw = cur.w;
    }
    // Flake smoldering & crumble to ash
    f.smoulder = std::max(0.0f, f.smoulder - dt * 0.55f);
    const float life_norm = f.age / std::max(0.1f, f.die);
    f.ash = clampF(1.0f - std::exp(-life_norm * life_norm), 0.0f, 1.0f);
    f.bow = 0.035f * std::sin(f.age * 3.2f + f.id);
    if (f.py < -7.5f || f.crumbling >= 1.0f) {
      // Shed final specks on landing / burnout
      if (rand01() < 0.4f) spawnSpeck(f.px * 0.25f, -cfg_.half_height_cm * 0.35f, 0.2f, false);
      f.alive = false;
    }
  }
  // Update flake poses
  for (auto& pose : flake_poses_) {
    // Match by id
    for (std::size_t fi = 0; fi < flakes_.size(); ++fi) {
      const auto& f = flakes_[fi];
      if (f.id != pose.id) continue;
      pose.alive = f.alive;
      pose.cx = f.px; pose.cy = f.py; pose.cz = f.pz;
      pose.qx = f.qx; pose.qy = f.qy; pose.qz = f.qz; pose.qw = f.qw;
      pose.ash = f.ash; pose.age = f.age; pose.smoulder = f.smoulder;
      break;
    }
  }
  if (static_cast<int>(flakes_.size()) > sum_.torn_flakes) sum_.torn_flakes = static_cast<int>(flakes_.size());
  sum_.active_flakes = active;
  (void)flake_local_pos_;
}

void PaperCombustion3DSolver::stepFirelight(float dt_s) {
  // Update 8 coarse burning blocks' smoothed total power & generate 64x48 firelight maps
  float total_p = 0.0f, max_p = 0.0f;
  for (const auto& b : fire_blocks_) {
    total_p += b.power;
    if (b.power > max_p) max_p = b.power;
  }
  fire_power_smooth_ += (total_p - fire_power_smooth_) * static_cast<float>(std::min(1.0, dt_s * 4.0));
  // Decay block power slightly between substeps
  for (auto& b : fire_blocks_) { b.power *= 0.86f; }

  sum_.fire_block_power_sum = total_p;
  sum_.fire_max_block_power = max_p;

  // Generate 64x48 (1024x768?) RGBA8 firelight map (fixed size 64x48 for fast WASM tick)
  const float inv_w = 1.0f / static_cast<float>(kLightMapW - 1);
  const float inv_h = 1.0f / static_cast<float>(kLightMapH - 1);
  for (int py = 0; py < kLightMapH; ++py) {
    const float wy = (static_cast<float>(py) * inv_h - 0.5f) * 72.0f;  // -36..+36 cm wall
    for (int px = 0; px < kLightMapW; ++px) {
      const float wx = (static_cast<float>(px) * inv_w - 0.5f) * 96.0f;  // -48..+48 cm wall
      float sx_sum = 0.0f, sy_sum = 0.0f, sw = 0.0f;
      for (const auto& b : fire_blocks_) {
        if (b.power <= 0.005f) continue;
        const float dx = wx - b.x_cm;
        const float dy = wy - (b.y_cm + 1.2f);
        const float d2 = dx * dx + dy * dy + 8.0f;
        const float cnt = b.power * 18.0f / d2;
        sx_sum += cnt * dx;
        sy_sum += cnt * dy;
        sw += cnt;
      }
      const float lit = clampF(sw / (1.0f + 0.65f * sw), 0.0f, 1.0f);
      float dirx = (sw > 0.01f) ? (sx_sum / (sw + 1e-5f)) : 0.0f;
      float diry = (sw > 0.01f) ? (sy_sum / (sw + 1e-5f)) : 0.0f;
      const float dl = std::hypot(dirx, diry);
      if (dl > 0.01f) { dirx /= dl; diry /= dl; }
      const std::size_t o = static_cast<std::size_t>(py * kLightMapW + px) * 4u;
      wall_light_rgba_[o + 0u] = static_cast<std::uint8_t>(lit * 255.0f + 0.5f);
      wall_light_rgba_[o + 1u] = static_cast<std::uint8_t>(clampF(dirx * 0.5f + 0.5f, 0.0f, 1.0f) * 255.0f + 0.5f);
      wall_light_rgba_[o + 2u] = static_cast<std::uint8_t>(clampF(diry * 0.5f + 0.5f, 0.0f, 1.0f) * 255.0f + 0.5f);
      wall_light_rgba_[o + 3u] = 255u;
      // Sheet light map uses same grid projected over paper extents
      const float px_cm = wx;
      const float py_cm = wy;
      float sp = 0.0f, sdx = 0.0f, sdy = 0.0f;
      for (const auto& b : fire_blocks_) {
        if (b.power <= 0.005f) continue;
        const float dx = px_cm - b.x_cm, dy = py_cm - b.y_cm;
        const float d2 = dx * dx + dy * dy + 2.0f;
        sp += b.power * 16.0f / d2;
        sdx += b.power * 16.0f * dx / d2;
        sdy += b.power * 16.0f * dy / d2;
      }
      const float slit = clampF(sp / (1.0f + 0.8f * sp), 0.0f, 1.0f);
      sheet_light_rgba_[o + 0u] = static_cast<std::uint8_t>(slit * 255.0f + 0.5f);
      sheet_light_rgba_[o + 1u] = static_cast<std::uint8_t>(clampF(sdx * 0.25f + 0.5f, 0.0f, 1.0f) * 255.0f + 0.5f);
      sheet_light_rgba_[o + 2u] = static_cast<std::uint8_t>(clampF(sdy * 0.25f + 0.5f, 0.0f, 1.0f) * 255.0f + 0.5f);
      sheet_light_rgba_[o + 3u] = 255u;
    }
  }
}

void PaperCombustion3DSolver::updateSummary() {
  int solid_n = 0, char_n = 0, scorch_n = 0, stain_n = 0;
  double rem_mass = 0.0, heat_sum = 0.0;
  float max_heat = 0.0f;
  for (int j = 1; j <= ny_; ++j) {
    for (int i = 1; i <= nx_; ++i) {
      const std::size_t k = idxB(i, j);
      const float c = C_[k];
      const float f = F_[k];
      rem_mass += static_cast<double>(c) * static_cast<double>(f);
      heat_sum += static_cast<double>(T_[k]);
      if (T_[k] > max_heat) max_heat = T_[k];
      if (c > static_cast<float>(kGone)) {
        ++solid_n;
        if (f < 0.45f) ++char_n;
        if (S_[k] > 0.20f) ++scorch_n;
        if (Y_[k] > 0.15f) ++stain_n;
      }
    }
  }
  const double inv_n = 100.0 / static_cast<double>(std::max(1, nx_ * ny_));
  sum_.sim_time_s = static_cast<double>(clock_);
  sum_.remaining_mass_pct = 100.0 * rem_mass / static_cast<double>(std::max(1, init_cells_));
  sum_.solid_area_pct = solid_n * inv_n;
  sum_.charred_area_pct = char_n * inv_n;
  sum_.scorched_area_pct = scorch_n * inv_n;
  sum_.stained_area_pct = stain_n * inv_n;
  sum_.mean_heat_01 = heat_sum / static_cast<double>(std::max(1, nx_ * ny_));
  const float base_cur = (max_heat > 0.001f) ? (max_heat / static_cast<float>(kHeatRange)) : 0.0f;
  sum_.max_heat_01 = clampF(base_cur, 0.0f, 1.0f);
  sum_.peak_steel_equiv_c = 20.0 + 1050.0 * static_cast<double>(sum_.max_heat_01);
  sum_.flaming_rate_cm2_s = flaming_;
  sum_.glowing_area_cm2 = glowing_;
  sum_.active_cracks = static_cast<int>(crack_tips_.size());
  sum_.crumbled_cells = crumbled_cells_;
  sum_.ignited = lit_;
  sum_.fully_burned = (sum_.solid_area_pct < 6.0 && sum_.remaining_mass_pct < 4.0 && lit_);
  sum_.day_mode = cfg_.day_mode;

  // Compute sheet curl / max displacement
  float max_disp = 0.0f, max_curl = 0.0f;
  for (int k = 0; k < n_sheet_; ++k) {
    if (!sh_member_[k]) continue;
    const std::size_t p = static_cast<std::size_t>(k) * 4u;
    const std::size_t q = static_cast<std::size_t>(k) * 3u;
    const float dx = sh_pos_[p + 0u] - sh_rest_[q + 0u];
    const float dy = sh_pos_[p + 1u] - sh_rest_[q + 1u];
    const float dz = sh_pos_[p + 2u] - sh_rest_[q + 2u];
    const float d = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (d > max_disp) max_disp = d;
    const float z = sh_pos_[p + 2u];
    if (z > max_curl) max_curl = z;
    const float nz = sh_normal_[q + 2u];
    if (1.0f - nz > max_curl * 0.25f) max_curl = std::max(max_curl, (1.0f - nz) * 1.4f);
  }
  sum_.sheet_max_disp_cm = max_disp;
  sum_.sheet_max_curl_cm = max_curl;

  // Preset names & phase description
  switch (cfg_.preset) {
    case PaperBurnPreset::DryLetterSheet:
      sum_.preset_name = "Uncoated Dry Letter Paper (Rapid Lateral Propagation & Brittle Char Crack)";
      break;
    case PaperBurnPreset::ThinTissueWisp:
      sum_.preset_name = "Thin Translucent Tissue Sheet (Fast Burn, Tight Char Curl & Flakes)";
      break;
    case PaperBurnPreset::WindFannedPhoto:
      sum_.preset_name = "Resin-Coated Photo Print with Strong Draught (Wind-Leaned Flame & Detached Flakes)";
      break;
    case PaperBurnPreset::CoatedPhotoPrint:
    default:
      sum_.preset_name = "Resin-Coated 6-Inch Photo Print (Blistering Coat, Scorch/Brown, Char & Curl)";
      break;
  }
  if (!lit_) {
    sum_.phase_label = "IDLE / UNLIT PRINT";
    sum_.outcome_label = "WAITING FOR IGNITION (CLICK IGNITE OR HOLD FLAME)";
  } else if (sum_.fully_burned) {
    if (sum_.burnout_time_s < 0.0) sum_.burnout_time_s = static_cast<double>(clock_);
    sum_.phase_label = "FULL BURNOUT / ASH";
    sum_.outcome_label = "PAPER CONSUMED TO EMBERS, FLAKES & ASH";
  } else if (sum_.solid_area_pct < 55.0) {
    sum_.phase_label = "CHAR CRACKING, CURLING & FLAKE TEARING";
    sum_.outcome_label = "CHAR SHRINKS INTO HOLES, CURLS & SHEDS DETACHED BURNING FLAKES";
  } else if (sum_.solid_area_pct < 90.0) {
    sum_.phase_label = "FLAMING PYROLYSIS & ICONIC BLACK CHAR EDGE";
    sum_.outcome_label = "FIRE CLIMBS UPWARD OVER SCORCHED SOFTENING SHEET";
  } else {
    sum_.phase_label = "SCORCHING & COAT BLISTERING AHEAD OF FIRE";
    sum_.outcome_label = "THERMAL CONDUCTION & YELLOW-BROWN STAIN FRONT ADVANCING";
  }
}

float PaperCombustion3DSolver::hashNoise2(double x, double y, std::uint32_t salt) const noexcept {
  return valueNoise2(x, y, cfg_.seed + salt);
}

float PaperCombustion3DSolver::rand01() noexcept {
  rng_ = rng_ * 1664525u + 1013904223u;
  return static_cast<float>((rng_ >> 8u) & 0xFFFFu) / 65536.0f;
}

float PaperCombustion3DSolver::randSigned() noexcept {
  return rand01() * 2.0f - 1.0f;
}

PaperBurnSummary PaperCombustion3DSolver::step(double dt_s) {
  const double dt = clampD(dt_s, 0.0, 0.05);
  if (dt <= 0.0) return sum_;
  // World-up projected onto the upright sheet: (0, 1)
  const double ux = 0.0;
  const double uy = 1.0;

  // 1. Optional wind-fan acceleration
  if (cfg_.wind_fan_enabled && lit_) {
    rate_multiplier_ = std::min(2.2f, rate_multiplier_ + static_cast<float>(dt) * 0.18f);
  } else {
    rate_multiplier_ = std::max(1.0f, rate_multiplier_ - static_cast<float>(dt) * 0.3f);
  }

  // 2. Step 2D burn field (conducts, climbs gas, pyrolyzes, chars, crumbles, cracks)
  if (x0_ <= x1_ || T_[idxB(1, 1)] > 0.0f || lit_) {
    stepBurn(dt, ux, uy);
  }

  // 3. Step PBD deformable sheet
  stepSheet(static_cast<float>(dt));
  sheetUploadParticles();

  // 4. Periodically detect torn-off pieces (flakes) every 0.25 s
  if (++piece_tick_ % 12 == 0 && lit_ && sum_.solid_area_pct < 95.0) {
    sheetDetectPieces(true);
  } else {
    sheetDetectPieces(false);
  }

  // 5. Step torn flakes, embers/ash specks, smoke wisps, firelight, and 3D flame volume
  stepFlakes(static_cast<float>(dt));
  stepSpecks(static_cast<float>(dt), sum_.day_mode ? 2.2f : 1.0f);
  stepWisps(static_cast<float>(dt));
  stepFirelight(dt);
  buildGas3D();

  // 6. Update telemetry summary & history
  updateSummary();
  hist_timer_ += static_cast<float>(dt);
  if (hist_timer_ >= 0.15f || history_.empty()) {
    hist_timer_ = 0.0f;
    history_.push_back({static_cast<double>(clock_), sum_.mean_heat_01,
                        sum_.flaming_rate_cm2_s, static_cast<double>(sum_.sheet_max_curl_cm)});
    if (history_.size() > 400u) history_.erase(history_.begin());
  }
  (void)ux; (void)uy;
  return sum_;
}

std::string PaperCombustion3DSolver::statusJson() const {
  char buf[1536];
  std::snprintf(
      buf, sizeof(buf),
      "{\"sim_time_s\":%.2f,\"preset_name\":\"%s\",\"phase_label\":\"%s\",\"outcome_label\":\"%s\","
      "\"remaining_mass_pct\":%.1f,\"solid_area_pct\":%.1f,\"charred_area_pct\":%.1f,"
      "\"scorched_area_pct\":%.1f,\"stained_area_pct\":%.1f,\"mean_heat_01\":%.3f,"
      "\"max_heat_01\":%.3f,\"peak_temp_c\":%.0f,\"flaming_cm2_s\":%.2f,\"glowing_cm2\":%.2f,"
      "\"active_cracks\":%d,\"torn_flakes\":%d,\"active_flakes\":%d,\"active_embers\":%d,"
      "\"active_ash\":%d,\"active_wisps\":%d,\"sheet_links\":%d,\"broken_links\":%d,"
      "\"crumbled_cells\":%d,\"sheet_curl_cm\":%.2f,\"sheet_disp_cm\":%.2f,\"sheet_stretch\":%.2f,"
      "\"fire_power\":%.3f,\"smoke_height_cm\":%.1f,\"ignited\":%s,\"fully_burned\":%s,"
      "\"burnout_s\":%.2f,\"burn_nx\":%d,\"burn_ny\":%d,\"sheet_gx\":%d,\"sheet_gy\":%d}",
      sum_.sim_time_s, sum_.preset_name.c_str(), sum_.phase_label.c_str(), sum_.outcome_label.c_str(),
      sum_.remaining_mass_pct, sum_.solid_area_pct, sum_.charred_area_pct,
      sum_.scorched_area_pct, sum_.stained_area_pct, sum_.mean_heat_01,
      sum_.max_heat_01, sum_.peak_steel_equiv_c, sum_.flaming_rate_cm2_s, sum_.glowing_area_cm2,
      sum_.active_cracks, sum_.torn_flakes, sum_.active_flakes, sum_.active_embers,
      sum_.active_ash, sum_.active_wisps, sum_.sheet_links, sum_.broken_links,
      sum_.crumbled_cells, sum_.sheet_max_curl_cm, sum_.sheet_max_disp_cm, sum_.sheet_max_stretch,
      sum_.fire_block_power_sum, sum_.smoke_max_height_cm,
      sum_.ignited ? "true" : "false", sum_.fully_burned ? "true" : "false",
      sum_.burnout_time_s, nx_, ny_, gx_, gy_);
  return std::string(buf);
}

std::string PaperCombustion3DSolver::plotJson() const {
  std::string out = "{\"history\":[";
  for (std::size_t i = 0; i < history_.size(); ++i) {
    if (i) out.push_back(',');
    char b[96];
    std::snprintf(b, sizeof(b), "[%.2f,%.3f,%.2f,%.2f]",
                  history_[i].t, history_[i].heat, history_[i].flame, history_[i].disp);
    out += b;
  }
  out += "]}";
  return out;
}

}  // namespace ms
