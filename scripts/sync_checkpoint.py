#!/usr/bin/env python3
"""Checkpoint-sync simple-nic from upstream SiliconAIO assets and/or nickel.

This repository is a standalone checkpoint of selected SiliconAIO IP assets
(`ip/`) and the nickel `main/simple-kria` project. Use this script to pull
upstream changes deliberately instead of copying whole trees by hand.

Examples (from repository root):
  # Sync one or more IP components from a SiliconAIO checkout:
  python3 scripts/sync_checkpoint.py --siliconaio /path/to/siliconaio --ip eth-ibuf eth-ebuf

  # Sync all vendored IP components:
  python3 scripts/sync_checkpoint.py --siliconaio /path/to/siliconaio --all-ip

  # Sync project-owned files from a nickel checkout (path to nickel root or
  # directly to its main/simple-kria directory). Never overwrites this
  # repository's standalone Makefile, README.md, or LICENSE*:
  python3 scripts/sync_checkpoint.py --project-from-nickel /path/to/nickel

  # Verify vendored files match CHECKPOINT.json (no unrecorded edits/drift):
  python3 scripts/sync_checkpoint.py --check

After any sync, review `git diff` and re-run `make sim` (and `make xls` if
`rtl/*.x` or mover behavior changed, plus `make bit`/`bit-local` for hardware).
CHECKPOINT.json intentionally contains no wall-clock timestamps: an idempotent
re-sync of unchanged upstream content produces an empty git diff.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
MANIFEST = ROOT / "CHECKPOINT.json"

# Component name -> glob patterns relative to <siliconaio>/assets/<component>/.
IP_PATTERNS: dict[str, list[str]] = {
    "axil-regmap": ["rtl/axil_regmap.v"],
    "i2c-host": ["rtl/i2c_host.v"],
    "axi-dma-engine": ["rtl/axi_dma_*.v"],
    "dma-core": [
        "rtl/dma_*.v",
        "generate_ram.py",
        "generate_tag_ram.py",
        "templates/*.tpl",
    ],
    "eth-macphy10": [
        "rtl/*.v",
        "rtl/pma/pma10_us_gt.v",
        "rtl/pma/us_gth/gt_10ge.tcl",
        "sim/pma10_us_gt_stub.v",
        "LICENSE.upstream",
    ],
    "eth-if10": ["rtl/macphy10_top.sv", "rtl/macphy10_rx_cdc.sv"],
    "eth-ibuf": [
        "generate.py",
        "packet_buffer_adapter_schema.py",
        "templates/*.tpl",
    ],
    "eth-ebuf": [
        "generate.py",
        "packet_buffer_adapter_schema.py",
        "templates/*.tpl",
    ],
    "stream-sync-fifo": [
        "generate.py",
        "sync_fifo_adapter_schema.py",
        "templates/*.tpl",
    ],
    "stream-async-fifo": [
        "generate.py",
        "async_fifo_adapter_schema.py",
        "templates/*.tpl",
    ],
    "pcie-sq-engine": ["rtl/pcie_sq_engine.v"],
    "pcie-cq-engine": ["rtl/pcie_cq_engine.v"],
}

# Upstream project directories synced by --project-from-nickel (rtl/ is synced
# except rtl/xls/, which holds pre-generated XLS outputs managed by `make xls`).
PROJECT_DIRS = [
    "adapters",
    "constraints",
    "doc",
    "driver",
    "model",
    "sim",
    "syn",
    "tb",
]
PROJECT_EXCLUDE_FILES = {"Makefile", "README.md"}
PROJECT_SKIP_NAMES = {"__pycache__", ".pytest_cache", "results.xml"}


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def git_info(repo: Path, rel_scope: str) -> tuple[str, list[str]]:
    """Return (HEAD sha, sorted repo-relative dirty/untracked paths in scope)."""
    commit = subprocess.check_output(
        ["git", "-C", str(repo), "rev-parse", "HEAD"], text=True
    ).strip()
    out = subprocess.check_output(
        [
            "git", "-C", str(repo), "status", "--porcelain", "--",
            rel_scope,
        ],
        text=True,
    )
    dirty = []
    for line in out.splitlines():
        # Porcelain v1: XY<space>path (rename lines are "old -> new").
        p = line[3:].split(" -> ")[-1].strip().strip('"')
        dirty.append(p)
    return commit, sorted(set(dirty))


def load_manifest() -> dict:
    if MANIFEST.exists():
        return json.loads(MANIFEST.read_text(encoding="utf-8"))
    return {"schema_version": 1, "ip": {}, "project": {}}


def save_manifest(data: dict) -> None:
    MANIFEST.write_text(
        json.dumps(data, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )


def sync_ip(components: list[str], siliconaio: Path, manifest: dict) -> None:
    assets_root = siliconaio / "assets"
    if not assets_root.is_dir():
        sys.exit(f"error: {assets_root} does not exist (pass --siliconaio DIR)")
    unknown = sorted(set(components) - set(IP_PATTERNS))
    if unknown:
        sys.exit(
            f"error: unknown IP component(s): {', '.join(unknown)}\n"
            f"available: {', '.join(sorted(IP_PATTERNS))}"
        )

    for comp in components:
        src_dir = assets_root / comp
        dst_dir = ROOT / "ip" / comp
        if dst_dir.exists():
            shutil.rmtree(dst_dir)
        dst_dir.mkdir(parents=True)

        rel_files: set[str] = set()
        for pat in IP_PATTERNS[comp]:
            for p in src_dir.glob(pat):
                if p.is_file():
                    rel = str(p.relative_to(src_dir))
                    rel_files.add(rel)
                    target = dst_dir / rel
                    target.parent.mkdir(parents=True, exist_ok=True)
                    shutil.copy2(p, target)

        commit, dirty = git_info(siliconaio, f"assets/{comp}")
        manifest["ip"][comp] = {
            "upstream_asset": f"assets/{comp}",
            "upstream_commit": commit,
            "upstream_dirty": dirty,
            "files": {
                rel: sha256(dst_dir / rel) for rel in sorted(rel_files)
            },
        }
        print(
            f"[ip] {comp}: {len(rel_files)} files from {commit[:12]}"
            f"{f' (+{len(dirty)} dirty/untracked paths)' if dirty else ''}"
        )


def transform_project_text(text: str) -> str:
    return (
        text.replace("simple-kria", "simple-nic")
        .replace("simple_kria", "simple_nic")
        .replace("nickel-sim-", "simple-nic-sim-")
    )


def sync_project(nickel_arg: Path, manifest: dict) -> None:
    cand = nickel_arg / "main" / "simple-kria"
    if cand.is_dir():
        proj_src = cand
        nickel_repo = nickel_arg
        scope = "main/simple-kria"
    elif (nickel_arg / "Makefile").is_file():
        proj_src = nickel_arg
        nickel_repo = nickel_arg
        while nickel_repo != nickel_repo.parent and not (nickel_repo / ".git").exists():
            nickel_repo = nickel_repo.parent
        scope = "."
    else:
        sys.exit(
            f"error: {nickel_arg} is neither a nickel checkout root nor a "
            "main/simple-kria directory"
        )

    # Build destination -> source map for upstream project files.
    mapping: dict[Path, Path] = {}
    for sub in PROJECT_DIRS + ["rtl"]:
        for src in sorted((proj_src / sub).rglob("*")):
            if not src.is_file():
                continue
            rel = src.relative_to(proj_src)
            if any(part in PROJECT_SKIP_NAMES for part in rel.parts):
                continue
            if sub == "rtl" and rel.parts[1] == "xls":
                continue
            dst_rel = Path(str(rel).replace("simple_kria", "simple_nic"))
            mapping[dst_rel] = src

    # Remove only files that the previous sync recorded and that disappeared.
    old_files = set(manifest.get("project", {}).get("files", {}))
    new_rel_names = {str(dst_rel) for dst_rel in mapping}
    for stale in sorted(old_files - new_rel_names):
        stale_path = ROOT / stale
        if stale_path.is_file():
            stale_path.unlink()
            print(f"[project] removed stale {stale}")

    for dst_rel, src in sorted(mapping.items(), key=lambda kv: str(kv[0])):
        text = src.read_text(encoding="utf-8")
        out = transform_project_text(text)
        dst = ROOT / dst_rel
        dst.parent.mkdir(parents=True, exist_ok=True)
        dst.write_text(out, encoding="utf-8")

    commit, dirty = git_info(nickel_repo, scope if scope != "." else "")
    manifest["project"] = {
        "upstream_path": "main/simple-kria",
        "upstream_commit": commit,
        "upstream_dirty": dirty,
        "note": (
            "Makefile, README.md and LICENSE* are intentionally NOT synced from "
            "upstream; review them manually when upstream changes."
        ),
        "files": {
            str(dst_rel): sha256(ROOT / dst_rel) for dst_rel in sorted(mapping)
        },
    }
    print(f"[project] synced {len(mapping)} files from {commit[:12]} ({scope})")
    print(
        "[project] note: review upstream Makefile/README.md changes manually; "
        "if rtl/*.x changed, run `make xls` before `make sim`."
    )


def check_manifest(manifest: dict) -> bool:
    ok = True
    for section in ("ip", "project"):
        for comp, info in sorted(manifest.get(section, {}).items()):
            if not isinstance(info, dict) or "files" not in info:
                continue
            prefix = Path("ip") / comp if section == "ip" else Path()
            expected = {Path(rel) for rel in info["files"]}
            if section == "ip":
                base = ROOT / prefix
                actual = {
                    p.relative_to(base)
                    for p in base.rglob("*")
                    if p.is_file() and "__pycache__" not in p.parts
                } if base.is_dir() else set()
                for extra in sorted(actual - expected):
                    print(f"[check] unexpected file: {base / extra}")
                    ok = False
            for rel, digest in info["files"].items():
                p = ROOT / prefix / rel
                if not p.is_file() or sha256(p) != digest:
                    print(f"[check] modified or missing: {p}")
                    ok = False
    return ok


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--siliconaio", type=Path, help="SiliconAIO checkout path")
    ap.add_argument("--all-ip", action="store_true", help="sync all IP components")
    ap.add_argument("--ip", nargs="+", metavar="COMP", help="sync listed IP components")
    ap.add_argument(
        "--project-from-nickel",
        type=Path,
        metavar="DIR",
        help="sync project files from nickel root or main/simple-kria",
    )
    ap.add_argument(
        "--check", action="store_true", help="verify files against CHECKPOINT.json"
    )
    args = ap.parse_args()

    manifest = load_manifest()
    if args.check and not (args.all_ip or args.ip or args.project_from_nickel):
        ok = check_manifest(manifest)
        print("checkpoint check: OK" if ok else "checkpoint check: FAILED")
        sys.exit(0 if ok else 1)

    did = False
    if args.all_ip or args.ip:
        if not args.siliconaio:
            sys.exit("error: --siliconaio DIR is required for IP sync")
        comps = sorted(IP_PATTERNS) if args.all_ip else list(args.ip)
        sync_ip(comps, args.siliconaio.resolve(), manifest)
        did = True
    if args.project_from_nickel:
        sync_project(args.project_from_nickel.resolve(), manifest)
        did = True

    if did:
        save_manifest(manifest)
        print(f"updated {MANIFEST.name}")
        print(
            "next: review `git diff`, then run "
            "`COCOTB_TEST_FILTER=test_top_smoke make sim` (quick) or `make sim` (full)."
        )
    elif not args.check:
        ap.print_help()


if __name__ == "__main__":
    main()
