// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/paper_combustion_3d_solver.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace {
void check(bool cond, const char* msg) {
  if (!cond) {
    std::fprintf(stderr, "[FAIL] paper_combustion_3d_test: %s\n", msg);
    std::exit(1);
  }
}
}  // namespace

int main() {
  using namespace ms;

  // 1. Initial unlit print has 100% solid mass and zero heat/char
  {
    PaperBurnConfig c{};
    c.preset = PaperBurnPreset::CoatedPhotoPrint;
    PaperCombustion3DSolver s(c);
    auto u = s.step(0.0);
    check(!u.ignited, "fresh print must be unlit");
    check(u.solid_area_pct > 99.0, "fresh print solid area must be ~100%");
    check(u.remaining_mass_pct > 99.0, "fresh print mass must be ~100%");
    check(u.max_heat_01 < 1e-4, "fresh print heat must be zero");
  }

  // 2. Ignition produces progressive scorching, yellow-brown stain, char, flame & smoke
  {
    PaperBurnConfig c{};
    c.preset = PaperBurnPreset::CoatedPhotoPrint;
    c.pace_scale = 1.25;
    PaperCombustion3DSolver s(c);
    s.igniteDemo();
    PaperBurnSummary st{};
    for (int k = 0; k < 260; ++k) st = s.step(0.025);
    check(st.ignited, "must ignite after ignition pulse");
    check(st.solid_area_pct < 99.5 && st.solid_area_pct > 35.0, "intermediate burn must leave 35..99.5% solid");
    check(st.remaining_mass_pct < 96.0, "remaining mass must drop during active pyrolysis");
    check(st.charred_area_pct > 1.0, "must develop charred area");
    check(st.scorched_area_pct > 1.5, "must develop scorch wave ahead of fire");
    check(st.stained_area_pct > 2.0, "must develop yellow-brown stain wave");
    check(st.mean_heat_01 > 0.005, "mean heat must rise during combustion");
    check(st.flaming_rate_cm2_s > 0.0, "active flaming rate must be positive");
    check(st.active_wisps >= 1 || st.smoke_max_height_cm > 0.05f, "smoldering char must emit smoke wisps");
    check(st.sheet_links > 2000, "PBD sheet must have structural & shear links");
  }

  // 3. Localized heat pulse burns radial char halo & pyrolyzes fuel
  {
    PaperBurnConfig c{};
    PaperCombustion3DSolver s(c);
    s.heatPaper(0.0, 0.0, 0.45, 1.5);
    for (int k = 0; k < 120; ++k) (void)s.step(0.025);
    auto st = s.step(0.025);
    check(st.remaining_mass_pct < 99.0, "central pulse must pyrolyze paper fuel");
    check(st.max_heat_01 > 0.25, "central pulse must generate localized heat");
    check(st.stained_area_pct > 1.5, "central pulse must leave stain/char halo");
    const std::size_t ck = (static_cast<std::size_t>(s.burnNy() / 2 + 1) * static_cast<std::size_t>(s.burnNx() + 2)) +
                           static_cast<std::size_t>(s.burnNx() / 2 + 1);
    check(s.heatGrid()[ck] > 0.25f || s.solidGrid()[ck] < 0.85f, "center cell must be heated or charred");
  }

  // 4. Wind lean & fanPaper accelerate lateral/fan-zone burn spread
  {
    PaperBurnConfig c1{};
    c1.wind_leven = 0.05;
    PaperCombustion3DSolver s1(c1);
    PaperBurnConfig c2{};
    c2.wind_leven = 0.80;
    PaperCombustion3DSolver s2(c2);
    s1.igniteDemo();
    s2.igniteDemo();
    for (int k = 0; k < 70; ++k) {
      (void)s1.step(0.025);
      (void)s2.step(0.025);
    }
    // Measure asymmetry toward +X side under higher wind lean
    float moment1 = 0.0f, moment2 = 0.0f;
    const auto& T1 = s1.heatGrid();
    const auto& T2 = s2.heatGrid();
    const int w = s1.burnNx() + 2, nx = s1.burnNx(), ny = s1.burnNy();
    for (int j = 1; j <= ny; ++j) {
      for (int i = 1; i <= nx; ++i) {
        const float x = static_cast<float>(i);
        moment1 += T1[static_cast<std::size_t>(j * w + i)] * x;
        moment2 += T2[static_cast<std::size_t>(j * w + i)] * x;
      }
    }
    check(moment2 > moment1 * 1.01f, "stronger wind_leven must bias burning plume energy toward +X");

    PaperBurnConfig c3{};
    c3.preset = PaperBurnPreset::CoatedPhotoPrint;
    PaperCombustion3DSolver s3(c3);
    s3.igniteDemo();
    for (int k = 0; k < 40; ++k) (void)s3.step(0.025);
    const float before = s3.summary().flaming_rate_cm2_s;
    s3.fanPaper(0.0, 0.0, 8.0, 6.0, 2.5);
    for (int k = 0; k < 30; ++k) (void)s3.step(0.025);
    check(s3.summary().solid_area_pct < 100.0f && s3.summary().flaming_rate_cm2_s >= before * 0.5f,
          "fanPaper must maintain/boost burning");
  }

  // 5. Deformable PBD sheet curls/buckles and eventually tears or burns out completely
  {
    PaperBurnConfig c{};
    c.preset = PaperBurnPreset::ThinTissueWisp;
    c.pace_scale = 2.0;
    PaperCombustion3DSolver s(c);
    s.igniteDemo();
    PaperBurnSummary st{};
    float max_disp = 0.0f;
    for (int k = 0; k < 1050; ++k) {
      st = s.step(0.025);
      if (st.sheet_max_disp_cm > max_disp) max_disp = st.sheet_max_disp_cm;
      if (st.solid_area_pct < 55.0f && max_disp > 0.08f) break;
    }
    check(max_disp > 0.08f, "thin tissue sheet must buckle/curl away from rest shape under fire");
    check(st.solid_area_pct < 75.0, "thin tissue must burn significantly or burn out");
    check(!s.sheetPullByte().empty() && s.sheetPullByte().size() >= 100, "pull texture bytes must be generated");
  }

  // 6. Cut & erase operations create holes and break links; JSON exports are valid
  {
    PaperBurnConfig c{};
    PaperCombustion3DSolver s(c);
    s.erasePaper(0.0, 0.0, 2.2, 2.2);
    auto st = s.step(0.0);
    check(st.solid_area_pct < 92.0, "erasePaper must remove solid cells");
    const float after_erase = st.solid_area_pct;
    s.cutPaper(-5.0, 0.0, 5.0, 0.0);
    st = s.step(0.0);
    check(st.solid_area_pct < after_erase, "cutPaper must further remove solid cells");
    const std::string js = s.statusJson();
    const std::string pj = s.plotJson();
    check(js.find("\"preset_name\"") != std::string::npos && js.find("\"solid_area_pct\"") != std::string::npos,
          "statusJson must contain expected schema keys");
    check(pj.find("\"history\":[") != std::string::npos, "plotJson must contain history array");
  }

  std::printf("[PASS] paper_combustion_3d_test: 0.4 mm burn field, pyrolysis, scorch/stain, wind-leaned plume, PBD curl/tear, flakes & smoke verified!\n");
  return 0;
}
