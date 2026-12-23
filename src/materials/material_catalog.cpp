// SPDX-License-Identifier: AGPL-3.0-only
#include "materials/material_spec.h"

#include <array>

namespace ms {

namespace {

// Seed baseline engineering materials spanning all flagship showcase regimes.
// Every record will be superseded/expanded by provenance-verified JSON parameter
// tables harvested in Phase 1 (research/extracted/).
constexpr std::array<MaterialSpec, 10> kSeedMaterials = {{
    {
        "clay_brick_common",
        "Fired Clay Brick (Common Masonry)",
        MaterialClass::MasonryConcrete,
        1920.0,     // density [kg/m^3]
        15.0e9,     // Young's modulus [Pa]
        0.20,       // Poisson's ratio
        1.5e6,      // tensile crack initiation [Pa]
        2.0e6,      // ultimate tensile [Pa]
        20.0e6,     // compressive strength [Pa]
        40.0,       // Mode-I fracture energy [J/m^2]
        1473.15,    // softening/vitrification [K]
        0.72,       // thermal conductivity [W/(m*K)]
        840.0,      // specific heat [J/(kg*K)]
        5.5e-6,     // thermal expansion [1/K]
        1e-9,       // electrical conductivity [S/m]
        1.0,        // relative permeability
        4.5,        // relative permittivity
        "EN-1996-1-1:Eurocode6-seed",
    },
    {
        "concrete_c30_37",
        "Structural Concrete C30/37",
        MaterialClass::MasonryConcrete,
        2400.0,
        33.0e9,
        0.20,
        2.9e6,
        3.2e6,
        38.0e6,
        140.0,
        1500.15,
        1.65,
        880.0,
        10.0e-6,
        1e-4,
        1.0,
        6.0,
        "EN-1992-1-1:Eurocode2-seed",
    },
    {
        "steel_rha_mil_a_12560",
        "Rolled Homogeneous Armor Steel (RHA)",
        MaterialClass::MetalAlloy,
        7850.0,
        210.0e9,
        0.29,
        850.0e6,
        1050.0e6,
        1100.0e6,
        45000.0,
        1793.15,
        42.0,
        470.0,
        11.5e-6,
        5.0e6,
        200.0,
        1.0,
        "MIL-DTL-12560:RHA-seed",
    },
    {
        "steel_4340_drivetrain",
        "AISI 4340 Alloy Steel (Gears & Differentials)",
        MaterialClass::MetalAlloy,
        7850.0,
        205.0e9,
        0.29,
        792.0e6,
        1110.0e6,
        1150.0e6,
        52000.0,
        1700.15,
        44.5,
        475.0,
        12.3e-6,
        4.0e6,
        150.0,
        1.0,
        "JohnsonCook1985:AISI4340-seed",
    },
    {
        "ceramic_sic_armor",
        "Sintered Silicon Carbide (SiC) Armor Ceramic",
        MaterialClass::CeramicGlass,
        3160.0,
        410.0e9,
        0.16,
        350.0e6,
        400.0e6,
        3900.0e6,
        45.0,
        3003.15,
        120.0,
        750.0,
        4.0e-6,
        1e-2,
        1.0,
        9.7,
        "HolmquistJohnson2005:SiC-seed",
    },
    {
        "glass_soda_lime",
        "Annealed Soda-Lime Float Glass",
        MaterialClass::CeramicGlass,
        2500.0,
        72.0e9,
        0.22,
        45.0e6,
        50.0e6,
        800.0e6,
        8.5,
        1000.15,
        1.05,
        840.0,
        8.6e-6,
        1e-12,
        1.0,
        7.3,
        "ASTM-C1036:SodaLimeGlass-seed",
    },
    {
        "timber_pine_c24",
        "Structural Scots Pine Timber (C24, Longitudinal)",
        MaterialClass::TimberWood,
        420.0,
        11.0e9,
        0.35,
        14.0e6,
        24.0e6,
        21.0e6,
        250.0,
        573.15,
        0.13,
        1600.0,
        4.0e-6,
        1e-11,
        1.0,
        2.5,
        "EN-338:C24-Timber-seed",
    },
    {
        "rubber_natural_vulcanized",
        "Vulcanized Natural Rubber (NR Elastomer)",
        MaterialClass::PolymerElastomer,
        930.0,
        2.5e6,
        0.495,
        8.0e6,
        22.0e6,
        30.0e6,
        12000.0,
        473.15,
        0.15,
        1900.0,
        220.0e-6,
        1e-14,
        1.0,
        2.8,
        "Treloar:NaturalRubber-seed",
    },
    {
        "al_6061_t6",
        "Aluminum 6061-T6 Alloy",
        MaterialClass::MetalAlloy,
        2700.0,     // density [kg/m^3]
        68.9e9,     // Young's modulus [Pa]
        0.33,       // Poisson's ratio
        324.0e6,    // tensile yield strength [Pa]
        350.0e6,    // ultimate tensile strength [Pa]
        360.0e6,    // compressive yield/strength [Pa]
        15000.0,    // Mode-I fracture energy [J/m^2]
        925.15,     // melting point [K]
        167.0,      // thermal conductivity [W/(m*K)]
        896.0,      // specific heat [J/(kg*K)]
        23.6e-6,    // thermal expansion [1/K]
        2.5e7,      // electrical conductivity [S/m]
        1.0,        // relative permeability
        1.0,        // relative permittivity
        "JohnsonCook1985:Al6061T6-seed",
    },
    {
        "ti_6al_4v",
        "Titanium Alloy Ti-6Al-4V (Grade 5)",
        MaterialClass::MetalAlloy,
        4430.0,     // density [kg/m^3]
        113.8e9,    // Young's modulus [Pa]
        0.342,      // Poisson's ratio
        1098.0e6,   // tensile yield strength [Pa]
        1170.0e6,   // ultimate tensile strength [Pa]
        1200.0e6,   // compressive strength [Pa]
        32000.0,    // Mode-I fracture energy [J/m^2]
        1878.0,     // melting point [K]
        6.7,        // low thermal conductivity [W/(m*K)] -> adiabatic shear bands
        526.0,      // specific heat [J/(kg*K)]
        8.6e-6,     // thermal expansion [1/K]
        5.8e5,      // electrical conductivity [S/m]
        1.0,        // relative permeability
        1.0,        // relative permittivity
        "Lesuer2000:Ti6Al4V-LLNL-seed",
    },
}};

}  // namespace

const MaterialSpec* seedMaterialCatalog(std::size_t& out_count) noexcept {
  out_count = kSeedMaterials.size();
  return kSeedMaterials.data();
}

const MaterialSpec* findSeedMaterial(std::string_view id) noexcept {
  for (const auto& mat : kSeedMaterials) {
    if (mat.id == id) {
      return &mat;
    }
  }
  return nullptr;
}

}  // namespace ms
