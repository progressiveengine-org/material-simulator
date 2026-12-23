# Google Drive 30 TB Research Vault & Rolling Local-Buffer Sync

Raw research assets (open-access PDFs, Europe PMC JATS XMLs, Sandia/LANL/LLNL/NASA technical reports, open textbooks, material property datasets, and any private user-purchased references) quickly grow to tens or hundreds of gigabytes. They are **never committed to Git**. Instead, they are archived in the owner's **30 TB Google Drive** vault while the local machine acts strictly as a bounded temporary buffer.

## 1. Canonical Vault Folder Layout

```text
Google Drive:/material-simulator-vault/
├── bundles/                           # Deterministic .tar.gz wave bundles (1 API call per batch)
├── snapshots/                         # Gzipped corpus.sqlite & manifest checkpoints
├── datasets/                          # Open material tables (Materials Project, NIST, OpenKIM, CODATA)
└── paywall_acquired/                  # Strictly private user-purchased papers/textbooks (never public Git)
```

## 2. Rolling Local-Buffer & Bundle-Flush Strategy (Low Local Disk + Rate-Limit Immunity)

On machines with tight free local disk space (e.g., ~7 GiB free) and shared Drive API per-minute query quotas:
1. Stage downloaded open-access papers and chunked Markdown texts locally under `vault_staging/papers/` while keeping staged size safely below **2.0 GiB** (preserving >= 4 GiB free disk headroom).
2. Run quantitative KoiCompute subagent curation over the local `<= 24 KB` Markdown chunks.
3. Run `tools/harvest/buffer_flush_gdrive.py` to pack the staged batch into **one deterministic `.tar.gz` bundle** (`ms_<label>_<timestamp>.tar.gz`) and upload it with a **single** `gdrive mutate upload` call (avoiding per-file Drive API rate limits).
4. Record `(bundle_name, sha256, bytes, file_count, members)` in `research/manifests/vault_bundles.jsonl` (Git-tracked) and private Drive file IDs locally in `vault_staging/gdrive_bundles_local.jsonl` (gitignored).
5. Only **after** `gdrive readonly info` confirms an exact byte-size match on Google Drive, pass `--evict-after-verify` to delete the local staged raw files immediately while retaining SQLite metadata, manifests, and extracted parameter tables locally.

```bash
python3 tools/harvest/buffer_flush_gdrive.py \
  --repo-root . \
  --label wave01 \
  --bundles-folder-id "<BUNDLES_FOLDER_ID>" \
  --snapshots-folder-id "<SNAPSHOTS_FOLDER_ID>" \
  --upload-sqlite \
  --evict-after-verify
```

## 3. Integrity & Licensing Rules

1. Every archived file is content-addressed by `SHA-256` inside `research/manifests/vault_bundles.jsonl`.
2. Only **metadata, DOI/arXiv/OSTI/NTRS IDs, sanitized English manifests, paywall wishlists, and verbatim-verified numeric parameter tables** enter Git.
3. Any user-purchased paywalled material stays strictly inside private `paywall_acquired/` on Google Drive and is never redistributed in the public `AGPL-3.0-only` repository.
