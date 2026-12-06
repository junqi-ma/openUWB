#!/usr/bin/env python3
# Copyright (c) 2026 OpenUWB Contributors
# SPDX-License-Identifier: GPL-3.0-or-later

"""Manage optional large datasets documented in testdata/MANIFEST.json."""

import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import urllib.request


REPO_ROOT = Path(__file__).resolve().parents[1]
MANIFEST_PATH = REPO_ROOT / "testdata" / "MANIFEST.json"


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def load_manifest(path: Path) -> dict:
    with path.open("r", encoding="utf-8") as f:
        return json.load(f)


def select_datasets(manifest: dict, names: list[str], fetch_all: bool) -> list[dict]:
    datasets = manifest.get("datasets", [])
    if fetch_all or not names:
        return datasets
    by_name = {d["name"]: d for d in datasets}
    selected = []
    for n in names:
        if n not in by_name:
            raise KeyError(f"Unknown dataset: {n}")
        selected.append(by_name[n])
    return selected


def cmd_list(manifest: dict) -> int:
    print(f"Manifest version {manifest.get('version')} (archive commit: {manifest.get('git_commit')})")
    print(f"Default URL base: {manifest.get('default_url_base')}")
    print()
    print(f"{'Name':<58} {'Size (MB)':>10} {'Status':>10}")
    print("-" * 82)
    for d in manifest.get("datasets", []):
        p = REPO_ROOT / d["path"]
        status = "present" if p.is_file() else "missing"
        size_mb = d["size_bytes"] / (1024 * 1024)
        print(f"{d['name']:<58} {size_mb:>10.2f} {status:>10}")
    return 0


def cmd_verify(datasets: list[dict]) -> int:
    ok = True
    for d in datasets:
        p = REPO_ROOT / d["path"]
        if not p.is_file():
            print(f"[MISSING] {d['path']}")
            ok = False
            continue
        actual_size = p.stat().st_size
        actual_hash = sha256_file(p)
        if actual_size != d["size_bytes"] or actual_hash != d["sha256"]:
            print(
                f"[FAIL] {d['path']}: size={actual_size} (expected {d['size_bytes']}), "
                f"sha256={actual_hash} (expected {d['sha256']})"
            )
            ok = False
        else:
            print(f"[OK] {d['path']} ({actual_size} bytes)")
    return 0 if ok else 1


def cmd_from_git(manifest: dict, datasets: list[dict]) -> int:
    commit = manifest["git_commit"]
    for d in datasets:
        rel_path = d["path"]
        dest = REPO_ROOT / rel_path
        dest.parent.mkdir(parents=True, exist_ok=True)
        print(f"Restoring {rel_path} from git commit {commit}...")
        subprocess.run(
            ["git", "-C", str(REPO_ROOT), "checkout", commit, "--", rel_path],
            check=True,
        )
    return cmd_verify(datasets)


def cmd_download(datasets: list[dict], url_base: str) -> int:
    base = url_base.rstrip("/")
    for d in datasets:
        dest = REPO_ROOT / d["path"]
        if dest.is_file() and sha256_file(dest) == d["sha256"]:
            print(f"[SKIP] {d['path']} already present and verified")
            continue
        dest.parent.mkdir(parents=True, exist_ok=True)
        url = f"{base}/{d['name']}"
        tmp_dest = dest.with_suffix(dest.suffix + ".part")
        print(f"Downloading {url} -> {d['path']}...")
        with urllib.request.urlopen(url) as resp, tmp_dest.open("wb") as out:
            shutil.copyfileobj(resp, out)
        os.replace(tmp_dest, dest)
    return cmd_verify(datasets)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, default=MANIFEST_PATH)
    parser.add_argument("--list", action="store_true", help="List manifest datasets and local status")
    parser.add_argument("--verify", action="store_true", help="Verify SHA-256 of local datasets")
    parser.add_argument("--from-git", action="store_true", help="Restore datasets from recorded git commit")
    parser.add_argument("--url-base", type=str, default=None, help="Download datasets from base URL")
    parser.add_argument("--dataset", action="append", default=[], help="Dataset name to operate on (repeatable)")
    parser.add_argument("--all", action="store_true", help="Select all datasets in manifest")
    args = parser.parse_args()

    manifest = load_manifest(args.manifest)

    if args.list or not (args.verify or args.from_git or args.url_base is not None):
        return cmd_list(manifest)

    selected = select_datasets(manifest, args.dataset, args.all)
    if args.from_git:
        return cmd_from_git(manifest, selected)
    if args.url_base is not None:
        return cmd_download(selected, args.url_base or manifest["default_url_base"])
    if args.verify:
        return cmd_verify(selected)
    return 0


if __name__ == "__main__":
    sys.exit(main())
