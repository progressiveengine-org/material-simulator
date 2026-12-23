#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-only
"""Targeted Wave 2+ literature harvester reusing the core multi-source API wrappers
from `harvest_tier1.py`, feeding a custom query pack JSON into the existing
`vault_staging/corpus.sqlite` database."""

from __future__ import annotations

import argparse
import json
import sys
import tempfile
from pathlib import Path

from harvest_tier1 import (
    download_oa_fulltexts,
    harvest_arxiv,
    harvest_europepmc,
    harvest_ntrs,
    harvest_openalex,
    harvest_osti,
)
from vault_db import VaultDB


def main() -> int:
    parser = argparse.ArgumentParser(description="Run targeted Wave 2+ literature harvest.")
    parser.add_argument("--repo-root", default=".", help="Path to material-simulator repository")
    parser.add_argument("--query-pack", default="research/wave2_targeted_queries.json", help="Relative path to query pack JSON")
    parser.add_argument("--per-query", type=int, default=8, help="Max results per API query")
    parser.add_argument("--download-arxiv", type=int, default=14, help="Max new arXiv PDFs to download")
    parser.add_argument("--download-osti", type=int, default=12, help="Max new DOE OSTI PDFs to download")
    parser.add_argument("--download-ntrs", type=int, default=6, help="Max new NASA NTRS PDFs to download")
    parser.add_argument("--download-xml", type=int, default=6, help="Max new Europe PMC JATS XMLs to download")
    parser.add_argument("--min-free-gb", type=float, default=3.5, help="Minimum free local disk GiB floor")
    parser.add_argument("--skip-openalex", action="store_true", help="Skip OpenAlex queries")
    args = parser.parse_args()

    repo = Path(args.repo_root).resolve()
    pack = json.loads((repo / args.query_pack).read_text(encoding="utf-8"))
    vault_dir = repo / "vault_staging"
    db = VaultDB(vault_dir / "corpus.sqlite")

    with tempfile.TemporaryDirectory(prefix="ms_wave2_") as td:
        tmpdir = Path(td)
        for dom in pack["domains"]:
            print(f"[Wave2 Harvest] {dom['id']} ({dom['key']}) ...", flush=True)
            n_arx = harvest_arxiv(db, dom, min(args.per_query, 8))
            n_oa = 0 if args.skip_openalex else harvest_openalex(db, dom, min(args.per_query, 12))
            n_epmc = harvest_europepmc(db, dom, min(args.per_query, 8), tmpdir)
            n_osti = harvest_osti(db, dom, min(args.per_query, 8))
            n_ntrs = harvest_ntrs(db, dom, min(args.per_query, 8))
            print(
                f"  -> arxiv={n_arx}, openalex={n_oa}, epmc={n_epmc}, osti={n_osti}, ntrs={n_ntrs}",
                flush=True,
            )

    allowed = {d["id"] for d in pack["domains"]}
    dl_stats = download_oa_fulltexts(
        db,
        vault_dir,
        max_arxiv=args.download_arxiv,
        max_osti=args.download_osti,
        max_ntrs=args.download_ntrs,
        max_xml=args.download_xml,
        min_free_gb=args.min_free_gb,
        allowed_domains=allowed,
        prefer_recent_upsert=True,
    )
    stats = db.export_manifests(repo / "research/manifests")
    db.close()

    print("WAVE 2 HARVEST SUMMARY:", json.dumps({**stats, "downloads": dl_stats}, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
