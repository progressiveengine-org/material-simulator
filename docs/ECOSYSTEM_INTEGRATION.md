# Progressive Engine Material Physics Ecosystem SDK (`pe_physics_mat` 6.0)

`pe_physics_mat` provides a zero-breakage, header-only C++26 multiphysics bridge that brings validated Material Simulator 6.0 constitutive laws directly into sibling Progressive Engine simulators without modifying `external/progressive-engine`.

## 1. Integration with `drivesim-org/driving-simulator.cpp`

Include `<pe_physics_mat/drivesim_bridge.h>` (namespace `pe_mat::drivesim`):

- `evaluateAsphaltPass(axle_load_kn, pavement_temp_c, speed_m_s)` — Prony + WLF temperature-shifted asphalt dynamic modulus $E^*$, permanent rutting increment, and Miner alligator fatigue damage.
- `evaluateTireRubberGrip(normal_load_n, slip_ratio, tread_temp_c, water_film_mm, max_hist_strain)` — Ogden + Mullins hyperelastic tread rubber grip with thermal bell curve and hydroplaning decay.
- `stepBrakeDiscThermal(prev_temp_c, braking_power_w, air_speed_m_s, dt_s, carbon_ceramic)` — Ventilated cast-iron / carbon-ceramic rotor thermal balance up to 1180 C, pad fade, coning warpage, and thermal craze cracking.
- `evaluateFrontalCrashRail(mass_kg, impact_speed_m_s, aluminum_rail)` — Abramowicz–Jones progressive accordion buckling + laminated PVB windshield damage.
- `evaluateDifferentialLoad(torque_nm, oil_health_01)` & `evaluateGearboxToothStress(torque_nm, rpm, oil_health_01, gear_idx)` — ISO 6336-2/3 Hertzian contact pitting, Lewis root bending, Reynolds EHL oil film thickness, tooth fracture, and bearing seizure.
- `evaluateBridgeDeckContact(axle_load_kn, deck_deflection_mm, bridge_damage_01, speed_m_s)` — AASHTO LRFD dynamic impact factor and live drop-off detection on collapsing 3D bridges.
- `evaluateFrostHeaveRoad(pavement_temp_c, subgrade_moisture_01, freezing_days)` — Cryogenic ice-lens frost heave displacement and spring-thaw bearing collapse.

## 2. Integration with `progressiveengine-org/body-simulator`

Include `<pe_physics_mat/bodysim_bridge.h>` (namespace `pe_mat::bodysim`):

- `evaluateOgdenSoftTissue(stretch_lambda, mu_kpa, alpha, ultimate_kpa)` — Uniaxial incompressible Ogden soft tissue Cauchy stress & tear risk.
- `evaluateHgoAnisotropicTissue(stretch_lambda, c10_kpa, k1_kpa, k2, fiber_angle_deg)` — Holzapfel–Gasser–Ogden anisotropic arterial/tendon/dermis collagen fiber stiffening.
- `evaluateCorticalBone(applied_stress_mpa, strain_rate_s1, bmd_scale)` — Carter–Hayes density scaling and strain-rate toughening for cortical bone fracture.
- `evaluateCarreauYasudaBlood(shear_rate_s1, hematocrit_01)` — Carreau–Yasuda shear-thinning human whole blood viscosity & rouleaux regime.
- `stepBioheatAndBurn(prev_temp_c, prev_omega, ext_heat_w_m3, dt_s, perfusion_s1)` — Pennes bioheat perfusion & Henriques–Moritz Arrhenius 1st/2nd/3rd-degree burn integral.
- `evaluateMedicalXray(tissue_kind, thickness_cm, tube_kvp)` — NIST XCOM Beer–Lambert attenuation and Hounsfield Units (HU).
- `evaluateThoracicTrauma(projectile_ke_j, vest_areal_density_kg_m2, ceramic_strike_face_mm)` — NIJ 0101.06 clay Back-Face Signature (44 mm limit) & Lau–Viano Viscous Criterion ($V \cdot C$) behind-armor blunt trauma.

## 3. CMake Consumption

```cmake
add_subdirectory(external/material-simulator) # or find_package(pe_physics_mat REQUIRED)
target_link_libraries(my_simulator PRIVATE pe_physics_mat)
```

All functions are `inline`, `noexcept`, allocation-free, and verified by `tests/ecosystem_downstream_integration_test.cpp` and V&V 4.0 benchmarks (`VV-66`..`VV-73`).
