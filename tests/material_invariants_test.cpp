// SPDX-License-Identifier: AGPL-3.0-only
#include <cmath>
#include <cstddef>
#include <iostream>

#include "materials/material_spec.h"

#if MS_HAS_PROGRESSIVE_ENGINE
#include "core/version.h"
#endif

int main() {
  std::size_t count = 0;
  const ms::MaterialSpec* catalog = ms::seedMaterialCatalog(count);
  if (catalog == nullptr || count < 8) {
    std::cerr << "FAIL: seed material catalog unexpectedly small: " << count << "\n";
    return 1;
  }

  for (std::size_t i = 0; i < count; ++i) {
    const auto& m = catalog[i];
    if (!m.validateInvariants()) {
      std::cerr << "FAIL: invariant violation for material: " << m.id << "\n";
      return 1;
    }
    const double c_l = m.longitudinalWaveSpeedMS();
    if (!std::isfinite(c_l) || c_l <= 10.0 || c_l > 25000.0) {
      std::cerr << "FAIL: unphysical wave speed (" << c_l << " m/s) for: " << m.id << "\n";
      return 1;
    }
  }

  const auto* rha = ms::findSeedMaterial("steel_rha_mil_a_12560");
  if (rha == nullptr) {
    std::cerr << "FAIL: missing steel_rha_mil_a_12560\n";
    return 1;
  }
  const double steel_cl = rha->longitudinalWaveSpeedMS();
  if (steel_cl < 5500.0 || steel_cl > 6300.0) {
    std::cerr << "FAIL: RHA steel longitudinal sound speed out of range: " << steel_cl << "\n";
    return 1;
  }

  const auto* brick = ms::findSeedMaterial("clay_brick_common");
  if (brick == nullptr || brick->compressive_strength_pa <= brick->ultimate_tensile_pa) {
    std::cerr << "FAIL: masonry compressive strength must exceed tensile strength\n";
    return 1;
  }

#if MS_HAS_PROGRESSIVE_ENGINE
  std::cout << "Linked Progressive Engine version: " << fs::pe::VERSION_STRING << "\n";
#endif
  std::cout << "PASS: validated " << count << " seed materials (RHA c_L=" << steel_cl << " m/s)\n";
  return 0;
}
