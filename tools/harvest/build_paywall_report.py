#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-only
"""Build a prioritized Markdown & JSONL paywall acquisition wishlist combining
harvested closed-access scientific articles with canonical materials-science,
continuum mechanics, ballistics, structural, automotive, manufacturing, EM, and
quantum physics reference handbooks/standards."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

CANONICAL_PAYWALL_REFERENCES = [
    {
        "priority": "P0",
        "domain_ids": ["M01", "M02", "M06"],
        "kind": "handbook",
        "year": 2023,
        "title": "ASM Handbook Complete Reference Set (Vol. 1 Iron/Steel, Vol. 2 Nonferrous, Vol. 8 Mechanical Testing, Vol. 18 Friction/Lubrication/Wear, Vol. 19 Fatigue/Fracture)",
        "authors": ["ASM International Handbook Committee"],
        "publisher": "ASM International",
        "isbn": "978-1-62708-011-8",
        "why_needed": "Authoritative alloy constitutive, fatigue S-N, creep, heat-treatment, and tribology property tables for automotive drivetrains, armor steels, and tooling.",
        "status": "open_wishlist",
    },
    {
        "priority": "P0",
        "domain_ids": ["M01", "M04"],
        "kind": "handbook",
        "year": 2020,
        "title": "Roark's Formulas for Stress and Strain (9th Edition)",
        "authors": ["Richard G. Budynas", "Ali M. Sadegh"],
        "publisher": "McGraw-Hill",
        "isbn": "978-1-260-45375-1",
        "why_needed": "Closed-form analytical verification benchmarks for beams, slabs, plates, shells, contact stresses, buckling, and structural safety factors.",
        "status": "open_wishlist",
    },
    {
        "priority": "P0",
        "domain_ids": ["M05", "M07"],
        "kind": "textbook",
        "year": 2022,
        "title": "Armour: Materials, Theory, and Design (2nd Edition)",
        "authors": ["Paul J. Hazell"],
        "publisher": "CRC Press",
        "isbn": "978-0-367-71122-1",
        "why_needed": "End-to-end physics of metallic, ceramic, composite, spaced, NERA, ERA, and body-armor defeat mechanisms and penetration laws.",
        "status": "open_wishlist",
    },
    {
        "priority": "P0",
        "domain_ids": ["M05", "M02"],
        "kind": "textbook",
        "year": 1990,
        "title": "High Velocity Impact Dynamics",
        "authors": ["Jonas A. Zukas (Ed.)"],
        "publisher": "Wiley-Interscience",
        "isbn": "978-0-471-51444-2",
        "why_needed": "Foundational hydrocode equations of state (Mie-Gruneisen, Tillotson), shock waves, spallation, adiabatic shear bands, and ballistic perforation benchmarks.",
        "status": "open_wishlist",
    },
    {
        "priority": "P0",
        "domain_ids": ["M05"],
        "kind": "textbook",
        "year": 2018,
        "title": "Ballistics: Theory and Design of Guns and Ammunition (3rd Edition)",
        "authors": ["Donald E. Carlucci", "Sidney S. Jacobson"],
        "publisher": "CRC Press",
        "isbn": "978-1-138-05531-5",
        "why_needed": "Complete interior, exterior (6-DOF drag/spin/Magnus), and terminal ballistics equations across small arms, tank cannons, and artillery shells.",
        "status": "open_wishlist",
    },
    {
        "priority": "P0",
        "domain_ids": ["M04"],
        "kind": "standard",
        "year": 2023,
        "title": "EN Eurocodes Suite (EN 1992 Concrete, EN 1993 Steel, EN 1995 Timber, EN 1996 Masonry, EN 1997 Geotechnical)",
        "authors": ["CEN European Committee for Standardization"],
        "publisher": "CEN",
        "isbn": "",
        "why_needed": "Canonical design resistance, brick-mortar shear/compression, concrete slab thickness, timber orthotropy, and pile foundation bearing standards.",
        "status": "open_wishlist",
    },
    {
        "priority": "P0",
        "domain_ids": ["M06"],
        "kind": "standard",
        "year": 2019,
        "title": "ISO 6336 (Parts 1-6): Calculation of Load Capacity of Spur and Helical Gears & ISO 10300 Bevel Gears",
        "authors": ["ISO TC 60"],
        "publisher": "ISO",
        "isbn": "",
        "why_needed": "Industry verification standard for differential and gearbox contact pitting, tooth-root bending, scuffing, and fatigue safety factors.",
        "status": "open_wishlist",
    },
    {
        "priority": "P0",
        "domain_ids": ["M01", "M02"],
        "kind": "textbook",
        "year": 2017,
        "title": "Fracture Mechanics: Fundamentals and Applications (4th Edition)",
        "authors": ["Ted L. Anderson"],
        "publisher": "CRC Press",
        "isbn": "978-1-4987-2813-3",
        "why_needed": "Canonical LEFM, EPFM (J-integral, CTOD), dynamic crack arrest/branching, fatigue crack growth, and cohesive zone formulations.",
        "status": "open_wishlist",
    },
    {
        "priority": "P0",
        "domain_ids": ["M01", "M05"],
        "kind": "textbook",
        "year": 1994,
        "title": "Dynamic Behavior of Materials",
        "authors": ["Marc Andre Meyers"],
        "publisher": "Wiley-Interscience",
        "isbn": "978-0-471-58262-5",
        "why_needed": "High-strain-rate plasticity, Hugoniot shock compression, twinning, spall fracture, and dynamic failure of metals and ceramics.",
        "status": "open_wishlist",
    },
    {
        "priority": "P1",
        "domain_ids": ["M04"],
        "kind": "textbook",
        "year": 2004,
        "title": "Pavement Analysis and Design (2nd Edition)",
        "authors": ["Yang H. Huang"],
        "publisher": "Pearson Prentice Hall",
        "isbn": "978-0-13-142473-9",
        "why_needed": "Layered viscoelastic asphalt pavement mechanics, rutting, thermal cracking, and heavy-axle fatigue life modeling.",
        "status": "open_wishlist",
    },
    {
        "priority": "P1",
        "domain_ids": ["M10", "M06"],
        "kind": "textbook",
        "year": 2012,
        "title": "Manufacturing Automation: Metal Cutting Mechanics, Machine Tool Vibrations, and CNC Design (2nd Edition)",
        "authors": ["Yusuf Altintas"],
        "publisher": "Cambridge University Press",
        "isbn": "978-1-107-00148-0",
        "why_needed": "Authoritative 5-axis milling cutting-force equations, chip thickness geometry, chatter stability lobes, and thermal tool wear.",
        "status": "open_wishlist",
    },
    {
        "priority": "P0",
        "domain_ids": ["M10", "M01", "M02"],
        "kind": "textbook",
        "year": 1989,
        "title": "Metal Forming and the Finite-Element Method",
        "authors": ["Shiro Kobayashi", "Soo-Ik Oh", "Taylan Altan"],
        "publisher": "Oxford University Press",
        "isbn": "978-0-19-504402-7",
        "why_needed": "Canonical rigid-viscoplastic & elastic-plastic FEM formulations for hydraulic press forging, upsetting, extrusion, stamping, and die stress/cracking.",
        "status": "open_wishlist",
    },
    {
        "priority": "P0",
        "domain_ids": ["M10", "M02"],
        "kind": "textbook",
        "year": 2002,
        "title": "Mechanics of Sheet Metal Forming (2nd Edition)",
        "authors": ["Z. Marciniak", "J. L. Duncan", "S. J. Hu"],
        "publisher": "Butterworth-Heinemann",
        "isbn": "978-0-7506-5300-8",
        "why_needed": "Analytical & numerical equations for V-die bending, springback, necking, wrinkling, and Forming Limit Diagrams (FLD) crack forecasts.",
        "status": "open_wishlist",
    },
    {
        "priority": "P0",
        "domain_ids": ["M10", "M09", "M11"],
        "kind": "handbook",
        "year": 2015,
        "title": "Complete Casting Handbook: Metal Casting Processes, Metallurgy, Techniques and Design (2nd Edition)",
        "authors": ["John Campbell"],
        "publisher": "Butterworth-Heinemann",
        "isbn": "978-0-444-63509-9",
        "why_needed": "Definitive mold-filling fluid mechanics, bifilm/porosity defects, high-pressure die casting (HPDC), solidification shrinkage, and hot-tearing crack prediction.",
        "status": "open_wishlist",
    },
    {
        "priority": "P1",
        "domain_ids": ["M10", "M08", "M09"],
        "kind": "handbook",
        "year": 2008,
        "title": "Injection Molding Handbook (2nd Edition)",
        "authors": ["Tim A. Osswald", "Lih-Sheng Turng", "Paul J. Gramann"],
        "publisher": "Hanser",
        "isbn": "978-1-56990-420-6",
        "why_needed": "Polymer melt rheology (Cross-WLF), cavity pressure/filling, cooling shrinkage, warpage, weld lines, and vacuum thermoforming parameters.",
        "status": "open_wishlist",
    },
    {
        "priority": "P1",
        "domain_ids": ["M10", "M09"],
        "kind": "textbook",
        "year": 2010,
        "title": "Laser Material Processing (4th Edition)",
        "authors": ["William M. Steen", "Jyotirmoy Mazumder"],
        "publisher": "Springer",
        "isbn": "978-1-84996-061-8",
        "why_needed": "Laser beam absorption, melt-pool keyhole dynamics, assist-gas cutting kerf, plasma plume, and pulsed ablation modeling.",
        "status": "open_wishlist",
    },
    {
        "priority": "P1",
        "domain_ids": ["M08"],
        "kind": "textbook",
        "year": 2005,
        "title": "The Physics of Rubber Elasticity (3rd Edition)",
        "authors": ["L. R. G. Treloar"],
        "publisher": "Oxford University Press",
        "isbn": "978-0-19-857027-1",
        "why_needed": "Canonical elastomer network statistics, large-strain stress-stretch data, swelling, and viscoelastic hysteresis.",
        "status": "open_wishlist",
    },
    {
        "priority": "P1",
        "domain_ids": ["M08"],
        "kind": "textbook",
        "year": 2008,
        "title": "Paper Physics (2nd Edition, Papermaking Science and Technology Book 16)",
        "authors": ["Kaarlo Niskanen (Ed.)"],
        "publisher": "Paperi ja Puu Oy",
        "isbn": "978-952-5216-29-5",
        "why_needed": "Anisotropic cellulose fiber network elasticity, moisture hygroexpansion, creasing, folding, and tearing mechanics.",
        "status": "open_wishlist",
    },
    {
        "priority": "P1",
        "domain_ids": ["M12"],
        "kind": "textbook",
        "year": 2005,
        "title": "Computational Electrodynamics: The Finite-Difference Time-Domain Method (3rd Edition)",
        "authors": ["Allen Taflove", "Susan C. Hagness"],
        "publisher": "Artech House",
        "isbn": "978-1-58053-832-9",
        "why_needed": "Canonical Maxwell FDTD discretization, PML absorbing boundaries, dispersive materials, and coupled EM-thermal solvers.",
        "status": "open_wishlist",
    },
    {
        "priority": "P1",
        "domain_ids": ["M12"],
        "kind": "textbook",
        "year": 1998,
        "title": "Classical Electrodynamics (3rd Edition)",
        "authors": ["John David Jackson"],
        "publisher": "Wiley",
        "isbn": "978-0-471-30932-1",
        "why_needed": "First-principles electrostatics, magnetostatics, relativistic charged-particle motion, radiation, and waveguide physics for CRT & EM simulation.",
        "status": "open_wishlist",
    },
    {
        "priority": "P1",
        "domain_ids": ["M15", "M14"],
        "kind": "textbook",
        "year": 2020,
        "title": "Electronic Structure: Basic Theory and Practical Methods (2nd Edition)",
        "authors": ["Richard M. Martin"],
        "publisher": "Cambridge University Press",
        "isbn": "978-1-108-42990-0",
        "why_needed": "Definitive Kohn-Sham DFT, pseudopotentials, plane-wave/tight-binding methods, and ab-initio calculation of solid elastic and electronic properties.",
        "status": "open_wishlist",
    },
    {
        "priority": "P1",
        "domain_ids": ["M15", "M01"],
        "kind": "textbook",
        "year": 2005,
        "title": "Introduction to Solid State Physics (8th Edition)",
        "authors": ["Charles Kittel"],
        "publisher": "Wiley",
        "isbn": "978-0-471-41526-8",
        "why_needed": "Crystal lattices, elastic waves/phonons, free-electron Fermi gas, band theory, semiconductors, ferromagnetism, and superconductivity.",
        "status": "open_wishlist",
    },
    {
        "priority": "P1",
        "domain_ids": ["M13", "M09"],
        "kind": "textbook",
        "year": 2022,
        "title": "Atkins' Physical Chemistry (12th Edition)",
        "authors": ["Peter Atkins", "Julio de Paula", "James Keeler"],
        "publisher": "Oxford University Press",
        "isbn": "978-0-19-884781-6",
        "why_needed": "Thermochemistry, phase equilibria, electrochemistry, corrosion kinetics, and reaction dynamics.",
        "status": "open_wishlist",
    },
    {
        "priority": "P2",
        "domain_ids": ["M01", "M16"],
        "kind": "textbook",
        "year": 2016,
        "title": "Materials Selection in Mechanical Design (5th Edition)",
        "authors": ["Michael F. Ashby"],
        "publisher": "Butterworth-Heinemann",
        "isbn": "978-0-08-100599-6",
        "why_needed": "Cross-family material property charts (Ashby plots) spanning metals, ceramics, polymers, elastomers, foams, woods, and composites.",
        "status": "open_wishlist",
    },
]


def main() -> int:
    parser = argparse.ArgumentParser(description="Build paywall wishlist Markdown report and canonical reference catalog.")
    parser.add_argument("--repo-root", default=".", help="Path to material-simulator repository")
    args = parser.parse_args()

    repo = Path(args.repo_root).resolve()
    manifests = repo / "research" / "manifests"
    pw_path = manifests / "paywall_wishlist.jsonl"
    raw_pw = [
        json.loads(ln)
        for ln in pw_path.read_text(encoding="utf-8").splitlines()
        if ln.strip()
    ] if pw_path.is_file() else []

    books_path = manifests / "paywall_textbooks_catalog.jsonl"
    with books_path.open("w", encoding="utf-8") as fh:
        for b in CANONICAL_PAYWALL_REFERENCES:
            fh.write(json.dumps(b, ensure_ascii=False) + "\n")

    lines = [
        "# Paywall Acquisition Wishlist (Phase 1 — Wave 1)",
        "",
        "Closed-access scientific articles, handbooks, and engineering standards encountered during Phase 1 harvesting.",
        "Open-access preprints and government lab reports are downloaded directly into the 30 TB Google Drive vault;",
        "items below require institutional access, authorized preprints, or individual purchase.",
        "",
        "## 1. Canonical Reference Handbooks, Textbooks & Engineering Standards",
        "",
        "| Priority | Domains | Year | Kind | Title | Authors | Publisher / ISBN | Why Needed |",
        "|---|---|---|---|---|---|---|---|",
    ]
    for b in CANONICAL_PAYWALL_REFERENCES:
        doms = ", ".join(b["domain_ids"])
        auth = "; ".join(b["authors"])
        pub = f"{b['publisher']} ({b['isbn']})" if b["isbn"] else b["publisher"]
        lines.append(
            f"| `{b['priority']}` | {doms} | {b['year']} | {b['kind']} | {b['title']} | {auth} | {pub} | {b['why_needed']} |"
        )

    lines.extend([
        "",
        f"## 2. Harvested Closed-Access Journal Articles ({len(raw_pw)} total, Top 120 by Citations)",
        "",
        "| Priority | Domains | Year | Citations | Title | Authors | Venue | DOI / Link |",
        "|---|---|---:|---:|---|---|---|---|",
    ])
    for p in sorted(raw_pw, key=lambda x: x.get("cited_by_count", 0), reverse=True)[:120]:
        doms = ", ".join(p.get("domain_ids") or [])
        auth = "; ".join((p.get("authors") or [])[:4])
        if len(p.get("authors") or []) > 4:
            auth += " et al."
        doi = p.get("doi") or ""
        link = f"https://doi.org/{doi}" if doi else (p.get("source_url") or "")
        title = (p.get("title") or "").replace("|", "/")
        venue = (p.get("venue") or "").replace("|", "/")
        lines.append(
            f"| `{p.get('priority', 'P2')}` | {doms} | {p.get('year') or ''} | {p.get('cited_by_count', 0)} | "
            f"{title} | {auth} | {venue} | {link} |"
        )
        abs_txt = (p.get("abstract") or "").strip()
        if abs_txt:
            lines.append(f"> **Abstract ({doi or p.get('paper_key')})**: {abs_txt[:450]}")
            lines.append("")

    report_path = manifests / "paywall_wishlist_report.md"
    report_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"Wrote {report_path} ({len(CANONICAL_PAYWALL_REFERENCES)} canonical handbooks/standards + {len(raw_pw)} closed-access papers)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
