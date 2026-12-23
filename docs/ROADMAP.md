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
- [x] Execute & benchmark Wave 1 KoiCompute `deepseek-v4.1-flash-1214` subagent waves (`35/35` articles, `0` failures, `294` verbatim-verified parameters across `M01`-`M16`, `8.88 s/article`) into `research/extracted/`.
- [ ] Run Wave 2+ deep targeted harvesting (high-citation armor/ballistics, masonry/asphalt, automotive differential/gearbox, CNC/laser/soldering, CRT, ReaxFF/DFT) and expand curated parameter tables.
- [ ] Curate a structured catalog of real-world experimental benchmarks & reference videos (e.g., high-speed armor impact, glass fracture, masonry collapse, CNC cutting) for Phase 3-6 validation.

## Phase 2 — Universal `pe_materials` Database & Dual-Mode C++26 Solver Core (`pe_physics_mat`)
- [ ] Implement provenance-linked `pe_materials` JSON/C++26 registry covering metals, masonry, concrete, timber, glass, ceramics, rubbers, paper, fibers/composites, asphalt/soil, fluids, and energetics with temperature/strain-rate/humidity dependence.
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

## Phase 6 — Flagship Showcase 4: Fragile/Soft/Fibrous Materials & Precision Manufacturing
- [ ] Implement high-fidelity brittle fracture for annealed, tempered, and laminated glass & technical ceramics (dynamic crack branching, dicing, optical caustics/reflections via `pe_gi`).
- [ ] Implement hyperelastic/viscoelastic elastomers (rubber tires/seals with Mullins effect), anisotropic paper/cardboard (folding, creasing, tearing, moisture softening), and Cosserat-rod fibrous ropes/cables/braids (strand slip and snapping).
- [ ] Implement subtractive & thermal manufacturing sub-simulators:
  - **5-Axis CNC Milling**: toolpath engagement, chip formation, cutting forces, chatter vibration, tool wear, and thermal heating.
  - **Laser Material Processing**: Beer-Lambert absorption, cutting, keyhole welding, pulsed ablation, and plasma plume.
  - **Soldering Iron Lab**: heat conduction, rosin flux wetting, `Sn-Ag-Cu`/`Sn-Pb` melting/capillary fillet flow, intermetallic bonding, and PCB delamination limits.

## Phase 7 — Full Multiphysics: Electromagnetism, Optics, Plasma & Working CRT TV Benchmark
- [ ] Implement coupled Maxwell FDTD/FEM solvers: electrostatics, magnetostatics, Jiles-Atherton ferromagnetic hysteresis, eddy currents, Joule heating, Lorentz forces, dielectric breakdown/arcing, and compressible gas/plasma dynamics.
- [ ] Implement thermionic emission, electron optics, and relativistic Particle-in-Cell (`PIC`) charged-particle beam transport with cathodoluminescence phosphor response.
- [ ] **Flagship End-to-End Verification Benchmark**: Assemble and physically simulate a complete working **Cathode-Ray Tube (CRT) Television** from raw materials (glass vacuum envelope stress, heated tungsten/oxide cathode, Wehnelt grid, focusing anodes, copper/ferrite magnetic deflection yoke, shadow mask thermal expansion, RGB phosphor screen emitting a live raster image).

## Phase 8 — Multiscale Microstructure, Chemistry & Quantum Physics Bridge
- [ ] Implement Crystal Plasticity FEM (`CPFEM`), polycrystal Voronoi grain homogenization, and dislocation dynamics for metallurgical texture and anisotropy.
- [ ] Integrate classical & reactive Molecular Dynamics (`EAM`/`MEAM`/`Tersoff`/`ReaxFF`) for nanoscale fracture, friction, corrosion, oxidation, combustion, and polymer chemistry.
- [ ] Build ab-initio Quantum / Density Functional Theory (`DFT` / Tight-Binding) upscaling pipeline computing elastic stiffness tensors, phonon heat capacities, phase stability, electronic band structures, magnetism, and reaction barriers directly from first principles into `pe_materials` with quantified scale-bridging error bounds.
