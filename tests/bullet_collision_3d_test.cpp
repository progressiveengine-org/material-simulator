// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/bullet_collision_3d_solver.h"
#include "render/pe_scene_bridge.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace {

void check(bool cond, const char* msg) {
  if (!cond) {
    std::fprintf(stderr, "[FAIL] bullet_collision_3d_test: %s\n", msg);
    std::exit(1);
  }
}

void verifyMesh(const ms::BulletColMeshData& m, const char* tag) {
  const std::size_t nv = m.positions.size() / 3u;
  check(nv >= 40u && m.positions.size() == nv * 3u && m.normals.size() == nv * 3u &&
            m.colors.size() == nv * 3u && m.uvs.size() == nv * 2u && !m.indices.empty() &&
            (m.indices.size() % 3u == 0u),
        tag);
  for (std::uint32_t idx : m.indices) check(idx < nv, "Bullet collision mesh index out of bounds");
}

ms::BulletColSummary runCollision(ms::BulletCollision3DSolver& sim) {
  sim.fire();
  ms::BulletColSummary s{};
  for (int i = 0; i < 150; ++i) s = sim.step(0.016);
  return s;
}

}  // namespace

int main() {
  using namespace ms;

  // 1. 7.62 mm FMJ Supersonic Head-On Collision (1,680 m/s): Hydrodynamic 360-deg Splash Corona!
  {
    BulletColConfig c{};
    c.preset = BulletColPresetKind::FmjSupersonicSplash;
    c.left_speed_ms = 840.0;
    c.right_speed_ms = 840.0;
    c.caliber_mm = 7.62;
    c.offset_mm = 0.0;
    BulletCollision3DSolver sim(c);
    const auto s = runCollision(sim);
    std::printf("  [FMJ 1680m/s] P_H=%.2fGPa T=%.0fK mush=%.2fx corona=%.1fmm splash=%d regime=%s\n",
                s.hugoniot_pressure_gpa, s.interface_temp_k, s.left_mushroom_ratio,
                s.corona_radius_mm, s.splash_count, s.regime_code.c_str());
    check(s.collided && s.hugoniot_pressure_gpa > 3.0 && s.left_mushroom_ratio > 2.0 &&
              s.splash_count >= 80 && s.corona_radius_mm > 15.0,
          "Supersonic FMJ head-on collision must trigger >2x Taylor mushrooming & 360 deg hydrodynamic splash corona");
    verifyMesh(sim.buildBulletMesh(false), "Deformed left FMJ bullet mesh must be valid");
    verifyMesh(sim.buildBulletMesh(true), "Deformed right FMJ bullet mesh must be valid");
    verifyMesh(sim.buildCoronaDiskMesh(), "Glowing 360 deg splash corona disk mesh must be valid");

#if MS_HAS_PROGRESSIVE_ENGINE
    auto pe_sc = buildBulletCollision3DPEScene(sim);
    for (int v = 0; v < 4; ++v) {
      setBulletCollisionCameraView(pe_sc, v);
      syncBulletCollision3DPEScene(pe_sc, sim);
    }
#endif
  }

  // 2. Crimean / Gallipoli Soft Lead Minie Fusion Welding (410 + 410 m/s)!
  {
    BulletColConfig cf{};
    cf.preset = BulletColPresetKind::CrimeanLeadFusion;
    cf.left_speed_ms = 410.0;
    cf.right_speed_ms = 410.0;
    cf.caliber_mm = 11.4;
    cf.offset_mm = 0.0;
    BulletCollision3DSolver sim_f(cf);
    const auto sf = runCollision(sim_f);
    std::printf("  [Crimean Lead Fusion] T=%.0fK (melt=%.0fK) mush=%.2fx fused=%d\n",
                sf.interface_temp_k, sf.melt_temp_k, sf.left_mushroom_ratio, sf.fused_weld ? 1 : 0);
    check(sf.collided && sf.fused_weld && sf.interface_temp_k >= sf.melt_temp_k * 0.9 && sf.left_mushroom_ratio > 1.8,
          "Soft lead Minie head-on collision must pressure-weld into fused twin pancake");
  }

  // 3. Tungsten AP Core vs Soft FMJ: Asymmetric Splitting!
  {
    BulletColConfig ca{};
    ca.preset = BulletColPresetKind::ApTungstenSplit;
    ca.left_speed_ms = 920.0;
    ca.right_speed_ms = 840.0;
    ca.caliber_mm = 12.7;
    ca.offset_mm = 0.0;
    BulletCollision3DSolver sim_a(ca);
    const auto sa = runCollision(sim_a);
    std::printf("  [Tungsten AP vs FMJ] L_mush=%.2fx R_mush=%.2fx split=%d\n",
                sa.left_mushroom_ratio, sa.right_mushroom_ratio, sa.core_split_target ? 1 : 0);
    check(sa.collided && sa.core_split_target && sa.right_mushroom_ratio > sa.left_mushroom_ratio + 0.7,
          "Hard tungsten AP core must deform far less than the shattered soft FMJ target");
  }

  // 4. Off-Axis Grazing Collision (offset = 5.2 mm): Torque Spin-Up & Deflection!
  {
    BulletColConfig cg{};
    cg.preset = BulletColPresetKind::GrazingRicochet;
    cg.left_speed_ms = 820.0;
    cg.right_speed_ms = 820.0;
    cg.caliber_mm = 7.62;
    cg.offset_mm = 5.2;
    BulletCollision3DSolver sim_g(cg);
    const auto sg = runCollision(sim_g);
    std::printf("  [Grazing 5.2mm] defl=%.1fdeg spin=%.1fkrad/s grazing=%d\n",
                sg.deflection_deg, sg.spin_rate_krad_s, sg.grazing_deflected ? 1 : 0);
    check(sg.collided && sg.grazing_deflected && sg.deflection_deg >= 10.0 && sg.spin_rate_krad_s >= 5.0,
          "Off-axis grazing collision must impart strong angular spin & deflect both bullets >=10 deg");
  }

  std::printf("[PASS] bullet_collision_3d_test: FMJ hydrodynamic splash, Crimean lead fusion weld, Tungsten AP split & grazing deflection verified!\n");
  return 0;
}
