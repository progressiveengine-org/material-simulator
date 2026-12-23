// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cmath>
#include <cstdint>

namespace ms {

/// Execution fidelity profile: interactive real-time (including integrated GPUs)
/// versus arbitrary-tolerance high-precision offline computation.
enum class SimulationMode : std::uint8_t {
  RealTime = 0,
  HighPrecision = 1,
};

/// Material physical family taxonomy matching the 16-domain literature schema.
enum class MaterialClass : std::uint8_t {
  MetalAlloy = 0,
  MasonryConcrete = 1,
  CeramicGlass = 2,
  TimberWood = 3,
  PolymerElastomer = 4,
  PaperCellulose = 5,
  FiberComposite = 6,
  SoilRockAsphalt = 7,
  FluidGasPlasma = 8,
  EnergeticExplosive = 9,
};

/// Physical thermodynamic and constitutive stability constants (SI units).
struct PhysicalInvariants {
  static constexpr double kMinDensityKgM3 = 1e-6;
  static constexpr double kMaxDensityKgM3 = 2.5e4;   // Above osmium for shock compression
  static constexpr double kMinPoissonRatio = -0.99;  // Auxetic lower thermodynamic bound
  static constexpr double kMaxPoissonRatio = 0.49999;// Near-incompressible elastomer bound
  static constexpr double kMinTemperatureK = 0.0;
  static constexpr double kDefaultAmbientK = 293.15; // 20 C
  static constexpr double kDefaultGravityMS2 = 9.80665;
  static constexpr double kStandardAtmospherePa = 101325.0; // CODATA 2022 1 atm
};

[[nodiscard]] inline constexpr bool isFinitePositive(double v) noexcept {
  return std::isfinite(v) && v > 0.0;
}

[[nodiscard]] inline constexpr bool isValidPoissonRatio(double nu) noexcept {
  return std::isfinite(nu) &&
         nu > PhysicalInvariants::kMinPoissonRatio &&
         nu < PhysicalInvariants::kMaxPoissonRatio;
}

}  // namespace ms
