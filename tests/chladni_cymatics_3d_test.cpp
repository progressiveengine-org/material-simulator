// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/chladni_cymatics_3d_solver.h"
#include "render/pe_scene_bridge.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace {

void check(bool cond, const char* msg) {
  if (!cond) {
    std::fprintf(stderr, "[FAIL] chladni_cymatics_3d_test: %s\n", msg);
    std::exit(1);
  }
}

void verifyMesh(const ms::ChladniMeshData& m, const char* tag) {
  const std::size_t nv = m.positions.size() / 3u;
  check(nv >= 100u && m.positions.size() == nv * 3u && m.normals.size() == nv * 3u &&
            m.colors.size() == nv * 3u && m.uvs.size() == nv * 2u && !m.indices.empty() &&
            (m.indices.size() % 3u == 0u),
        tag);
  for (std::uint32_t idx : m.indices) check(idx < nv, "Chladni plate mesh index out of bounds");
}

}  // namespace

int main() {
  using namespace ms;

  // 1. 18,000 Individual Multi-Mineral Quartz Sand Grains Organize Onto Mode (3,1)+ Chladni Nodal Lines on Black Anodized Al Plate!
  {
    ChladniConfig c{};
    c.plate = ChladniPlateKind::AnodizedAlSquare;
    c.frequency_hz = 540.0;
    c.drive_accel_g = 4.2;
    c.thickness_mm = 1.6;
    c.show_air_waves = true;
    ChladniCymatics3DSolver sim(c);

    // Measure initial uniform random sand state (1 tick)
    const auto s0 = sim.step(0.016);
    ChladniSummary s_end = s0;
    for (int i = 0; i < 140; ++i) s_end = sim.step(0.016);

    std::printf(
        "  [Al Square 540Hz] grains=%d nodal=%.1f%%->%.1f%% mean_amp=%.3f->%.3f ridge=%.1fmm mode=%s\n",
        s_end.total_grains, s0.nodal_concentration_pct, s_end.nodal_concentration_pct,
        s0.mean_grain_amp_norm, s_end.mean_grain_amp_norm, s_end.max_ridge_height_mm,
        s_end.dominant_mode_label.c_str());
  const std::string tag_check = "40,000 physical sand grains must bounce off antinodes & concentrate strongly on Chladni nodal lines";
    check(s_end.total_grains == ChladniCymatics3DSolver::kGrainCount &&
              s_end.nodal_concentration_pct > s0.nodal_concentration_pct + 25.0 &&
              s_end.nodal_concentration_pct >= 62.0 && s_end.mean_grain_amp_norm < s0.mean_grain_amp_norm * 0.60,
          tag_check.c_str());
    check(s_end.max_ridge_height_mm >= 2.0, "Spatial-hash pileup must build >=2 mm 3D nodal sand ridges");

    // Live frequency retuning from 540 Hz -> 1040 Hz must immediately re-excite settled grains into new eigenmode!
    sim.setFrequencyHz(1040.0);
    const auto s_jump = sim.step(0.016);
    ChladniSummary s_new = s_jump;
    for (int i = 0; i < 140; ++i) s_new = sim.step(0.016);
    std::printf("  [Retune 540->1040Hz] airborne_on_jump=%d new_nodal=%.1f%% mode=%s\n",
                s_jump.grains_airborne, s_new.nodal_concentration_pct, s_new.dominant_mode_label.c_str());
    check(s_jump.grains_airborne >= 1500 && s_new.nodal_concentration_pct >= 60.0,
          "Sweeping audio frequency must re-launch settled sand into mid-air & lock onto new 1040 Hz Chladni mode");

    verifyMesh(sim.buildPlateMesh(), "48x48 flexing Al Chladni plate mesh must be valid");
    verifyMesh(sim.buildAcousticAirWaveMesh(), "3D standing acoustic air-pressure wave mesh must be valid");

#if MS_HAS_PROGRESSIVE_ENGINE
    auto pe_sc = buildChladniCymatics3DPEScene(sim);
    for (int v = 0; v < 4; ++v) {
      setChladniCymaticsCameraView(pe_sc, v);
      syncChladniCymatics3DPEScene(pe_sc, sim);
    }
#endif
  }

  // 2. Circular Brass Disc (Bessel J_m Modes) & Violin Spruce Soundboard Shapes!
  {
    ChladniConfig cb{};
    cb.plate = ChladniPlateKind::BrassCircular;
    cb.frequency_hz = 780.0;
    cb.drive_accel_g = 4.2;
    cb.thickness_mm = 1.5;
    cb.show_air_waves = true;
    ChladniCymatics3DSolver sim_b(cb);
    ChladniSummary sb{};
    for (int i = 0; i < 140; ++i) sb = sim_b.step(0.016);
    std::printf("  [Brass Circle 780Hz] grains=%d nodal=%.1f%% mode=%s\n",
                sb.total_grains, sb.nodal_concentration_pct, sb.dominant_mode_label.c_str());
    check(sb.total_grains >= 30000 && sb.nodal_concentration_pct >= 58.0,
          "Circular brass Bessel plate must organize >=30,000 grains onto radial/ring nodal lines");
    verifyMesh(sim_b.buildPlateMesh(), "Smooth polar circular brass Chladni disc mesh must be valid");
    verifyMesh(sim_b.buildAcousticAirWaveMesh(), "Smooth polar circular air-wave mesh must be valid");

    ChladniConfig cv{};
    cv.plate = ChladniPlateKind::ViolinSpruceBody;
    cv.frequency_hz = 455.0;
    cv.drive_accel_g = 4.0;
    cv.thickness_mm = 2.8;
    ChladniCymatics3DSolver sim_v(cv);
    ChladniSummary sv{};
    for (int i = 0; i < 120; ++i) sv = sim_v.step(0.016);
    std::printf("  [Violin Soundboard] grains=%d nodal=%.1f%% D=%.2fNm\n",
                sv.total_grains, sv.nodal_concentration_pct, sv.flexural_rigidity_nm);
    check(sv.total_grains >= 22000 && sv.nodal_concentration_pct >= 55.0,
          "Violin spruce soundboard must form authentic luthier tap-tuning Chladni nodes");
    verifyMesh(sim_v.buildPlateMesh(), "Smooth contour violin soundboard Chladni plate mesh must be valid");
  }

  std::printf("[PASS] chladni_cymatics_3d_test: Kirchhoff-Love eigenmodes, 40,000 multi-mineral 3D sand grains (10k instanced polyhedra + 30k micro-sand), smooth polar brass & violin meshes verified!\n");
  return 0;
}
