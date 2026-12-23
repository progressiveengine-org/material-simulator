# Material Simulator — 8-Phase Milestone Roadmap (Date-Free)

Milestones are gated strictly by verifiable technical deliverables, physical validation benchmarks, and CI/test criteria rather than calendar dates. Progressive Engine compatibility with **DriveSim** and **Body Simulator** is validated as a hard gate on every engine extension.

---

## Phase 1 — Universal Materials & Physics Knowledge Base, 30 TB Vault & Architecture Foundation (Active)
- [x] Create public `progressiveengine-org/material-simulator` repository (`AGPL-3.0-only`).
- [x] Enforce strict English-only repository policy (`tools/check_english_only.py`, `.githooks/`, `.github/workflows/english-only.yml`) with `l10n/` isolation.
- [x] Embed `external/progressive-engine` git submodule and verify native C++26 build & physical invariant tests.
- [x] Publish system architecture, 8-phase roadmap, 16-domain (`M01`-`M16`) scientific literature taxonomy, Google Drive vault protocol, and KoiCompute subagent guide.
- [x] Provision `material-simulator-vault/` on the 30 TB Google Drive archive and verify rolling local-buffer `.tar.gz` flush & eviction (`Wave 1`: 295 files, `101.57 MiB` verified & evicted).
- [x] Run Wave 1 multi-source open-access literature harvesting across **arXiv**, **OpenAlex**, **Europe PMC**, **OSTI.gov (US DOE: Sandia/LANL/LLNL/ORNL)**, and **NASA NTRS** across all 16 domains (`797` unique records, `35` full texts chunked).
- [x] Build and maintain exhaustive **Paywall Acquisition Wishlist** (`paywall_wishlist.jsonl`, `paywall_wishlist.csv`, `paywall_wishlist_report.md`) covering closed-access papers (`21`), canonical engineering handbooks (`20`: ASM, Roark, Zukas, Hazell, Eurocodes, ISO 6336, Jackson, Kittel, Ashby, Martin), and standards.
- [x] Execute & benchmark Waves 1-13 KoiCompute `deepseek-v4.1-flash-1214` subagent curation (`371/371` full-text articles, `0` failures, **`3,522` unique deduplicated verbatim-verified parameters**, **`2,492` SI-normalized**, every single domain `M01`-`M16` carrying `109-350` verified records, `2,665` indexed corpus publications) and consolidate into `research/extracted/consolidated_materials_catalog.json`.
- [x] Ingest foundational open datasets (`NIST CODATA 2022` 355 constants, `NIH/NLM PubChem` all 118 periodic elements, `OpenKIM` 91 Born-stable elastic tensors across 12 elements, `Materials Project DFT Elastic 2015` 1,181 inorganic compounds `CC-BY-4.0` with 74 core engineering entries in Git) into `research/datasets/` & `material-simulator-vault/datasets/`.
- [x] Populate verified real-world & high-speed experimental reference video catalog (`research/manifests/reference_video_catalog.json`: `15` oEmbed-verified high-speed physics references across ballistics, hydraulic press + thermal imaging, 343k-800k fps glass fracture, masonry shake-table collapse, 5-axis CNC chip formation, and 380k fps CRT phosphor scanlines).
- [ ] Run Wave 14+ specialized literature harvesting as Phase 3-8 solvers demand deeper tables.

## Phase 2 — Universal `pe_materials` Database & Dual-Mode C++26 Solver Core (`pe_physics_mat`)
- [x] Implement provenance-linked C++26 `MaterialRegistry` loading CODATA 2022, 118 elements, DFT VRH elastic tensors, and all `3,522` curated literature records (`2,492` SI) across `M01`-`M16` (with domain/material/parameter queries and robust SI medians) + analytical constitutive evaluators (`Johnson-Cook`, `Mie-Gruneisen EOS`, `JWL` detonation EOS, `Tillotson` hypervelocity EOS, `JH-2` ceramics, `Archard` wear + `Basquin` fatigue, 3-point bending / cantilever balcony crack forecasts, vacuum-table holding shear).
- [x] Implement genuine dual-mode (`RealTime` / `HighPrecision`) spatial **2D/3D Co-Rotational Triangular & Tetrahedral (`Tet4`) FEM + Bažant-Griffith Energy-Regularized Continuum Fracture Engine** (`continuum_fem_fracture_solver.{h,cpp}`), **3D `Tet4` Radial-Return J2 Plasticity / Taylor-Quinney Adiabatic Heating / Ductile Fracture & 2D `MLS-MPM` (`APIC` + Hencky SVD J2 Plasticity + Spallation) Solver** (`mpm_and_3d_plasticity_solver.{h,cpp}`), **Phase 3-4 Civil/Pavement/Blast Engine** (`civil_asphalt_blast_solver.{h,cpp}`), **Phase 6 Manufacturing & Fibers Engine** (`manufacturing_fibers_solver.{h,cpp}`: Merchant-Oxley/Johnson-Cook metal milling & serrated/continuous chip formation with phantom cutter, press brake V-die springback, discrete Cosserat ropes, and anisotropic paper creasing/tearing), **Phase 7 Electromagnetics Engine** (`electromagnetics_fdtd_solver.{h,cpp}`: 2D TMz Maxwell FDTD Yee-grid with Mur ABC, eddy-current Joule heating, skin depth, and Jiles-Atherton ferromagnetic hysteresis), and **Phase 8 Multiscale Atomic-Quantum Bridge** (`multiscale_cpfem_md_dft_solver.{h,cpp}`: 24-grain FCC `CPFEM` polycrystal, Velocity-Verlet `MD` atomic crystal fracture, and `DFT -> VRH -> Debye` phonon heat capacity).
- [x] Integrate direct C++26 3D Progressive Engine scene-graph bridge (`src/render/pe_scene_bridge.{h,cpp}` linking `pe_engine`: `fs::Scene`, `fs::Mesh`, `fs::BufferGeometry`, `fs::Points`, `fs::boxGeometry`, `fs::cylinderGeometry`, `fs::sphereGeometry`, `fs::lambert`, `fs::phong`, `fs::Line`/`fs::LineSegments`, `fs::Raycaster` brick picking) across Masonry Collapse, Reinforced Concrete Rebar Slab, Metal Milling Workpiece & Phantom Cutter, Sloped Chobham/RHA Armor & Spall, Rotating Differential Gears & Flash Contact, Working CRT Beam, Dynamic Fracturing Continuum FEM Slabs, Coupled 2D Rosenthal Laser Thermal Wake, and 2D MLS-MPM Particle Clouds — plus the clean additive **`pe_physics_mat`** facade (`include/pe_physics_mat/pe_physics_mat.h`, zero submodule edits verified in CI) and `14/14` C++26 `ctest` suites green alongside the 26-export C-ABI Emscripten `.wasm` bridge (`src/wasm/ms_wasm_api.cpp`, `93 KB` `.wasm`, `18/18` Node.js WASM smoke tests green in CI) and the **10-tab live GitHub Pages Web Physics Lab** (`https://progressiveengine-org.github.io/material-simulator/`, responsive desktop/smartphone/400%-zoom with live C++26 WASM runtime + JS fallback and auto-detected EN/RU `l10n`).
- [ ] Expand `pe_materials` registry to ingest curated Wave 1-4+ extracted tables and temperature/strain-rate/humidity curves across all 10 material classes.
- [ ] Implement dual-mode execution core:
  - **Real-Time Mode**: GPU/SIMD XPBD + co-rotational FEM + bonded DEM + continuum damage + lumped/implicit heat diffusion, maintaining interactive frame rates on Intel Iris Xe integrated GPU and WebAssembly/WebGL2.
  - **High-Precision Offline Mode**: 64-bit implicit/explicit nonlinear FEM, MLS-MPM, state-based Peridynamics, phase-field fracture, and adaptive step/mesh convergence monitors.
- [ ] Integrate additive `pe_rhi_webgpu` / `pe_materials` / `pe_physics_mat` modules into Progressive Engine while keeping `driving-simulator.cpp` and `body-simulator` test suites 100% green.
- [ ] Build responsive WebAssembly + WebGL2/WebGPU shell (`web/`) verified on desktop, smartphone, and `100%-400%` browser zoom with automatic `pe_i18n` locale detection.

## Phase 3 — Flagship Showcase 1: Architecture, Civil Engineering & Progressive Collapse
- [ ] Implement brick-and-mortar discrete/continuum masonry solver with per-brick load, shear, bending, and real-time safety-factor (`SF`) heatmaps.
- [ ] Implement sequential failure, crack propagation, mortar debonding, and realistic progressive structural collapse with tumbling debris piles and dust/acoustic cues.
- [ ] Add reinforced concrete (rebar + Concrete Damaged Plasticity), cantilever balcony slab thickness analyzer, foundation pile soil-structure interaction, orthotropic wooden log cabin & furniture (bed/truss) builder, bridges, and high-rise frames.
- [ ] Add viscoelastic-viscoplastic asphalt pavement rutting and fatigue cracking under heavy rolling axle loads (upstream exportable to **DriveSim**).

## Phase 4 — Flagship Showcase 2: Ballistics, Modern Armor & Fragmentation Lab
- [ ] Implement full exterior & terminal ballistics for configurable projectiles (caliber, mass, ogive/fin geometry, alloy core/jacket/penetrator, muzzle velocity, spin, drag curve, HE/shaped-charge liner & fuse).
- [ ] Implement modern armor stack builder: soft Kevlar/UHMWPE & ceramic SAPI body armor, RHA steel, sloped/spaced plates, Chobham/NERA composites, ERA reactive tiles, and complete tank hull/turret test rigs.
- [ ] Implement shock Equations of State (`Mie-Gruneisen`, `Tillotson`, `JWL`), `Johnson-Cook` plasticity/damage, `JH-2` ceramic comminution, spallation, adiabatic shear banding, pyrophoric sparks, and HE shell fragmentation (`Mott` / peridynamics).
- [ ] Validate penetration depth (`V50`, ballistic limit velocity), cone angle, and debris clouds against open Sandia/LANL/BRL experimental datasets and real-world high-speed video references.

## Phase 5 — Flagship Showcase 3: Automotive & Mechanical Engineering (Strength, Wear, Fatigue & Heat)
- [ ] Implement parametric precision machine-element generators: inter-axle differentials (bevel/helical/planetary/Torsen/LSD), gearboxes, shafts, splines, rolling bearings, brake discs, and engine blocks.
- [ ] Couple Hertzian contact stress, tooth root bending (ISO 6336 / AGMA validation), sliding friction heat generation, thermal expansion/clearance loss, Archard wear volume evolution, and S-N / Paris-law cyclic fatigue life prediction.
- [ ] Export real-time calibrated wear/heat/strength models upstream into **DriveSim**.

## Phase 6 — Flagship Showcase 4: Hydraulic Presses, Molds, Casting, Machines & Fragile/Soft Materials
> **Asset-Priority Policy**: Industrial presses, 5-axis CNC mills, die-casting machines, and vacuum tables must ultimately achieve **bolt-level photorealistic fidelity**. Because authoring exact photorealistic CAD assemblies for complex industrial machinery requires substantial dedicated modeling time, full visual machine modeling is **intentionally deferred** to Phase 6+. During Phases 2-5, all press/forming/casting/machining physics are developed and validated against calibrated analytical boundary platens, dies, and virtual test rigs first.

- [ ] Implement **Multi-Hundred-Ton Hydraulic Press & Virtual UTM Lab**: configurable tonnage (`10 t - 2,000+ t`), interchangeable dies (flat anvil, V-die, stamping punch, extrusion), real-time force-displacement curves, live **crack-initiation and bending/buckling forecast overlays**, ductile barreling/heating, explosive hardened-steel/glass shatter, and brick/wood/paper-stack crushing.
- [ ] Implement **Press Molds, High-Pressure Die Casting (`HPDC`) & Polymer Injection Molding**: coupled melt flow (`pe_fluids`), air entrapment/porosity, Stefan solidification shrinkage, residual stress/warpage, hot-tearing crack prediction, and H13 tool-steel mold thermal/mechanical stress.
- [ ] Implement **Industrial Machine Tools & Fixturing**:
  - **Vacuum Tables / Chucks & Vacuum Thermoforming**: atmospheric differential clamping (`Delta P <= 101.3 kPa`), gasket seal physics, slip/lift-off checks under machining loads, and heated polymer sheet drape thinning over 3D molds.
  - **Press Brakes & Sheet Metal Forming**: V-die bending, neutral-axis shift, springback compensation, wrinkling/tearing Forming Limit Diagrams (`FLD`), and outer-bend crack forecasts.
  - **5-Axis CNC Milling & Lathes**: toolpath engagement, chip formation, cutting forces, chatter vibration, tool wear, and thermal heating.
  - **Laser Material Processing & Soldering Iron Lab**: Beer-Lambert absorption, cutting, keyhole welding, pulsed ablation, rosin flux wetting, `Sn-Ag-Cu`/`Sn-Pb` melting/capillary fillet flow, intermetallic bonding, and PCB delamination limits.
- [ ] Implement high-fidelity brittle fracture for annealed, tempered, and laminated glass & technical ceramics (dynamic crack branching, dicing, optical caustics via `pe_gi`), hyperelastic elastomers (rubber tires/seals with Mullins effect), anisotropic paper/cardboard (folding, creasing, tearing, moisture softening), and Cosserat-rod fibrous ropes/cables.

## Phase 7 — Full Multiphysics: Electromagnetism, Optics, Plasma & Working CRT TV Benchmark
- [ ] Implement coupled Maxwell FDTD/FEM solvers: electrostatics, magnetostatics, Jiles-Atherton ferromagnetic hysteresis, eddy currents, Joule heating, Lorentz forces, dielectric breakdown/arcing, and compressible gas/plasma dynamics.
- [ ] Implement thermionic emission, electron optics, and relativistic Particle-in-Cell (`PIC`) charged-particle beam transport with cathodoluminescence phosphor response.
- [ ] **Flagship End-to-End Verification Benchmark**: Assemble and physically simulate a complete working **Cathode-Ray Tube (CRT) Television** from raw materials (glass vacuum envelope stress, heated tungsten/oxide cathode, Wehnelt grid, focusing anodes, copper/ferrite magnetic deflection yoke, shadow mask thermal expansion, RGB phosphor screen emitting a live raster image).

## Phase 8 — Multiscale Microstructure, Chemistry & Quantum Physics Bridge
- [ ] Implement Crystal Plasticity FEM (`CPFEM`), polycrystal Voronoi grain homogenization, and dislocation dynamics for metallurgical texture and anisotropy.
- [ ] Integrate classical & reactive Molecular Dynamics (`EAM`/`MEAM`/`Tersoff`/`ReaxFF`) for nanoscale fracture, friction, corrosion, oxidation, combustion, and polymer chemistry.
- [ ] Build ab-initio Quantum / Density Functional Theory (`DFT` / Tight-Binding) upscaling pipeline computing elastic stiffness tensors, phonon heat capacities, phase stability, electronic band structures, magnetism, and reaction barriers directly from first principles into `pe_materials` with quantified scale-bridging error bounds.
