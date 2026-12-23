# 16-Domain Scientific Literature Taxonomy & Vault Policy

## 1. Comprehensive 16-Domain Taxonomy (`M01` - `M16`)

| ID | Key | Tier | Scope | Primary Open Sources |
|---|---|---|---|---|
| `M01` | `continuum_solid_mechanics_constitutive` | 1 | Linear/nonlinear elasticity, hyperelasticity (Neo-Hookean, Ogden, Mooney-Rivlin, Arruda-Boyce), elastoplasticity (J2, Johnson-Cook, Zerilli-Armstrong, GTN, Drucker-Prager, Mohr-Coulomb), viscoelasticity, creep | arXiv, OpenAlex, OSTI (DOE), NASA NTRS |
| `M02` | `fracture_damage_failure_mechanics` | 1 | Griffith/Irwin LEFM, J-integral, Paris law, continuum damage mechanics, phase-field fracture, XFEM, cohesive zone models, peridynamics, brittle branching, ductile tearing | arXiv, OpenAlex, OSTI (Sandia/LANL), NASA NTRS |
| `M03` | `computational_solvers_realtime_offline` | 1 | XPBD, Projective Dynamics, nonlinear FEM, MPM/MLS-MPM, bonded DEM, SPH, IPC collision barriers, GPU WGSL compute, adaptive real-time vs offline error-controlled coupling | arXiv (`cs.GR`, `physics.comp-ph`), OpenAlex, OSTI |
| `M04` | `structural_architecture_civil_geotech` | 1 | Masonry brick-mortar mechanics, reinforced concrete (CDP/K&C), progressive building collapse, orthotropic timber/wood, slabs/balconies/bridges/skyscrapers, foundation piles & soil-structure interaction, asphalt pavement rutting/cracking | OpenAlex, arXiv, Europe PMC, NIST/FHWA/OSTI |
| `M05` | `ballistics_armor_shock_hypervelocity` | 1 | Exterior & terminal ballistics, AP/APFSDS/HEAT/HE projectiles, RHA/ceramic/composite/NERA/ERA/body armor, Mie-Gruneisen/Tillotson/JWL EOS, JH-2 ceramic damage, spallation, adiabatic shear bands, Mott HE fragmentation, pyrophoric sparks | OSTI (LANL/LLNL/Sandia), NASA NTRS, OpenAlex, arXiv |
| `M06` | `metals_metallurgy_automotive_tribology` | 1 | Engineering alloys (steels, Al, Ti, Cu, W, Ni superalloys), phase diagrams, heat treatment, differential/gearbox/drivetrain Hertz contact & root bending, Archard wear, lubrication, S-N & thermo-mechanical engine block fatigue | OpenAlex, OSTI, NASA NTRS, arXiv |
| `M07` | `ceramics_glass_concrete_composites` | 1 | Soda-lime/borosilicate/tempered/laminated glass fracture, technical ceramics (Al2O3, SiC, B4C), CFRP/GFRP/Kevlar/UHMWPE laminates, delamination, Hashin/Puck failure | OpenAlex, arXiv, NASA NTRS, OSTI |
| `M08` | `polymers_elastomers_paper_fibers_ropes` | 1 | Vulcanized rubber (Mullins effect, hysteresis, tire-asphalt friction), thermoplastics/thermosets, paper/cardboard/cellulose fiber networks (creasing, tearing, moisture), ropes/braids/cables/textiles (Cosserat rods, yarn snap) | OpenAlex, arXiv, Europe PMC |
| `M09` | `thermodynamics_heat_phase_change_combustion` | 1 | Conduction/convection/radiation, Stefan melting/solidification, ablation, thermal shock, soldering metallurgy (Sn-Ag-Cu/Sn-Pb wetting, flux, IMC), combustion, detonation, sparks & embers | OSTI, NASA NTRS, OpenAlex, arXiv |
| `M10` | `manufacturing_presses_molds_cnc_laser` | 1 | Hydraulic presses & crushing/forging/stamping, sheet-metal bending/springback & FLD crack prediction, press molds, high-pressure die casting (HPDC) & injection molding (filling, solidification, porosity, hot tearing), vacuum tables/chucks & vacuum thermoforming, 5-axis CNC milling/lathes, laser cutting/keyhole welding/ablation | OpenAlex, OSTI, NASA NTRS, arXiv |
| `M11` | `fluid_dynamics_fsi_multiphase_acoustics` | 1 | Compressible blast waves, multiphase FSI, boiling/cavitation, granular collapse/debris flow, vibro-acoustics of impact, shattering, creaking, and gunfire | arXiv (`physics.flu-dyn`), NASA NTRS, OSTI, OpenAlex |
| `M12` | `electromagnetism_optics_plasma_crt` | 2 | Maxwell FDTD/FEM, ferromagnetism/Jiles-Atherton hysteresis, eddy currents, Joule heating, Lorentz forces, dielectric breakdown, thermionic emission, electron optics & PIC beams, CRT phosphors, spectral dispersion | arXiv (`physics.optics`, `physics.plasm-ph`), OSTI, OpenAlex |
| `M13` | `chemistry_corrosion_electrochemistry_reactions` | 2 | Chemical kinetics, oxidation/rust/corrosion, galvanic cells, acid/alkali degradation, polymer curing/aging, thermochemistry, ReaxFF reactive force fields | OpenAlex, Europe PMC, OSTI, arXiv |
| `M14` | `microstructure_crystal_plasticity_md` | 2 | Crystal Plasticity FEM (CPFEM), dislocation dynamics, polycrystal grain homogenization, classical MD (EAM/MEAM/Tersoff/LJ), FE2/HMM/Quasicontinuum multiscale bridging | arXiv (`cond-mat.mtrl-sci`), OSTI (Sandia LAMMPS), OpenAlex |
| `M15` | `quantum_mechanics_dft_solid_state` | 2 | Density Functional Theory (DFT), Kohn-Sham equations, pseudopotentials, tight-binding, electronic band structures, ab-initio elastic constants & phonons, quantum magnetism, tunneling, superconductivity | arXiv (`cond-mat`, `quant-ph`), OSTI, OpenAlex |
| `M16` | `open_databases_standards_validation_benchmarks` | 1 | Open material property repositories (Materials Project, NIST, AFLOW, OQMD, CODATA, OpenKIM), engineering standards (Eurocode, ACI, ASTM, ISO, MIL-STD, NIJ), experimental validation benchmarks & high-speed real-world reference video catalog | OpenAlex, OSTI, NASA NTRS, arXiv |

---

## 2. Open-Access First & Paywall Wishlist Policy

1. **Sanctioned Open-Access Sources Only (Zero Shadow Libraries)**:
   - Harvest aggressively from **arXiv** (PDF/HTML/TeX), **OpenAlex** (OA PDFs + full metadata + citation rankings), **Europe PMC** (PMC Open Access Subset JATS XML), **OSTI.gov** (US DOE public Sandia/LANL/LLNL/ORNL/Argonne reports), **NASA NTRS** (public NASA technical reports), and open datasets (NIST, Materials Project, OpenKIM).
   - Never scrape paywalled publishers or use shadow libraries.
   - Always record explicit per-item license (`CC BY`, `CC0`, `Public Domain`, `arXiv`, `US Gov`, etc.) and provenance URL.
2. **Exhaustive Paywall Wishlist (`research/manifests/paywall_wishlist.*`)**:
   - Every closed-access paper, textbook, or standard encountered during search or domain curation is logged automatically with:
     - `doi`, `isbn`, `openalex_id`, `arxiv_id`, `osti_id`,
     - `title`, `authors`, `year`, `venue`, `publisher`, `cited_by_count`,
     - official `abstract`, assigned `domain_ids`, `priority` (`P0` critical -> `P3` background),
     - `paywall_status` (`open_wishlist`, `found_preprint`, `purchased`, `licensed`, `skipped`).
   - User-purchased paywalled books/articles are kept strictly private in `Google Drive:/material-simulator-vault/paywall_acquired/` and never committed to public Git.
3. **Real-World Experimental & Video Reference Validation**:
   - Physical failure regimes (armor penetration, spalling, glass branching, masonry collapse, heavy-axle asphalt deformation, CNC chip formation) are cross-checked against peer-reviewed high-speed experimental datasets and a structured catalog of public real-world reference videos (timestamps, observed physical regime, projectile/material setup) tracked in `research/manifests/`.
4. **Storage Separation**:
   - Raw PDFs, JATS XMLs, open handbooks, and large datasets live exclusively in the **30 TB Google Drive vault** (`material-simulator-vault/`).
   - Git tracks only lightweight scripts, SHA-256 vault manifests, bibliographic catalogs, paywall wishlists, and verbatim-verified numeric parameter tables.
