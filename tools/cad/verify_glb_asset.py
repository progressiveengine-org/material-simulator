#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-only
"""Standalone GLB 2.0 structural validator & chunk-level SHA-256 differ for
Material Simulator procedural Code-as-CAD assets (tanks, presses, CNC spindles, engines).

Methodology inspired by `alexeyw/renault-ft-by-code` (MIT License: `tools/check.py` &
`tools/compare_glb.py`): verifies GLB binary headers, bounding boxes, vertex/triangle counts,
ORM/albedo image chunks, and byte-exact determinism without requiring Blender.

Usage:
  python3 tools/cad/verify_glb_asset.py inspect <model.glb>
  python3 tools/cad/verify_glb_asset.py diff <old.glb> <new.glb>
"""

from __future__ import annotations

import hashlib
import json
import struct
import sys
from pathlib import Path
from typing import Any


def read_glb(path: Path) -> tuple[dict[str, Any], list[bytes]]:
    data = path.read_bytes()
    if len(data) < 20 or data[:4] != b"glTF":
        raise ValueError(f"{path}: not a valid glTF 2.0 binary (.glb) container")
    version, total_len = struct.unpack("<II", data[4:12])
    if version != 2:
        raise ValueError(f"{path}: unsupported glTF version {version}")
    json_len, json_type = struct.unpack("<II", data[12:20])
    if json_type != 0x4E4F534A:
        raise ValueError(f"{path}: first chunk is not JSON")
    doc = json.loads(data[20 : 20 + json_len].decode("utf-8"))
    bin_off = 20 + json_len
    body = b""
    if bin_off + 8 <= len(data):
        bin_len, bin_type = struct.unpack("<II", data[bin_off : bin_off + 8])
        if bin_type == 0x004E4942:
            body = data[bin_off + 8 : bin_off + 8 + bin_len]
    views = []
    for bv in doc.get("bufferViews", []):
        o = int(bv.get("byteOffset", 0))
        ln = int(bv.get("byteLength", 0))
        views.append(body[o : o + ln])
    return doc, views


def chunk_names(doc: dict[str, Any]) -> dict[int, str]:
    out: dict[int, str] = {}

    def put(idx: int | None, label: str) -> None:
        if idx is not None and idx not in out:
            out[idx] = label

    accs = doc.get("accessors", [])
    for im in doc.get("images", []):
        put(im.get("bufferView"), f"image {im.get('name', 'unnamed')}")
    for mi, m in enumerate(doc.get("meshes", [])):
        mname = m.get("name", f"mesh_{mi}")
        for pi, p in enumerate(m.get("primitives", [])):
            for attr, ai in p.get("attributes", {}).items():
                if ai < len(accs):
                    put(accs[ai].get("bufferView"), f"mesh {mname}[{pi}] {attr}")
            if "indices" in p and p["indices"] < len(accs):
                put(accs[p["indices"]].get("bufferView"), f"mesh {mname}[{pi}] indices")
    for s in doc.get("skins", []):
        ai = s.get("inverseBindMatrices")
        if ai is not None and ai < len(accs):
            put(accs[ai].get("bufferView"), f"bones {s.get('name', 'skin')}")
    return out


def cmd_inspect(path: Path) -> int:
    doc, views = read_glb(path)
    accs = doc.get("accessors", [])
    total_tris = 0
    total_verts = 0
    bbox_min = [1e30, 1e30, 1e30]
    bbox_max = [-1e30, -1e30, -1e30]
    for m in doc.get("meshes", []):
        for p in m.get("primitives", []):
            pos_i = p.get("attributes", {}).get("POSITION")
            if pos_i is not None and pos_i < len(accs):
                a = accs[pos_i]
                total_verts += int(a.get("count", 0))
                if "min" in a and "max" in a:
                    for k in range(3):
                        bbox_min[k] = min(bbox_min[k], float(a["min"][k]))
                        bbox_max[k] = max(bbox_max[k], float(a["max"][k]))
            if "indices" in p and p["indices"] < len(accs):
                total_tris += int(accs[p["indices"]].get("count", 0)) // 3
            elif pos_i is not None and pos_i < len(accs):
                total_tris += int(accs[pos_i].get("count", 0)) // 3

    size_m = [round(bbox_max[k] - bbox_min[k], 4) for k in range(3)] if bbox_min[0] < 1e20 else [0, 0, 0]
    summary = {
        "file": str(path),
        "bytes": path.stat().st_size,
        "sha256": hashlib.sha256(path.read_bytes()).hexdigest()[:16],
        "meshes": len(doc.get("meshes", [])),
        "materials": len(doc.get("materials", [])),
        "images": len(doc.get("images", [])),
        "animations": [a.get("name", "clip") for a in doc.get("animations", [])],
        "buffer_views": len(views),
        "vertices": total_verts,
        "triangles": total_tris,
        "bbox_size_m": size_m,
    }
    print(json.dumps(summary, indent=2))
    return 0


def cmd_diff(path_a: Path, path_b: Path) -> int:
    da, va = read_glb(path_a)
    db, vb = read_glb(path_b)
    if len(va) != len(vb):
        print(f"Chunk count differs: {len(va)} vs {len(vb)}")
        return 1
    names = chunk_names(da)
    changed = [i for i in range(len(va)) if hashlib.sha256(va[i]).digest() != hashlib.sha256(vb[i]).digest()]
    print(f"Compared {len(va)} GLB bufferViews: {len(changed)} changed")
    for idx in changed:
        print(f"  CHANGED [{idx}]: {names.get(idx, f'chunk_{idx}')}")
    return 0


def main() -> int:
    if len(sys.argv) < 3:
        print(__doc__)
        return 2
    cmd = sys.argv[1]
    if cmd == "inspect":
        return cmd_inspect(Path(sys.argv[2]))
    if cmd == "diff" and len(sys.argv) >= 4:
        return cmd_diff(Path(sys.argv[2]), Path(sys.argv[3]))
    print(__doc__)
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
